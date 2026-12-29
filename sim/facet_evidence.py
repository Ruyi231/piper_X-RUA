"""Challenge an isolated coarse label using independent *measured* surfaces.

This can refine an analysis result, never the clearance cloud. Coordinates are
world mm; camera tuples use the same cleaned depth in metres as local_fusion.
"""
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from .perception import spatial_samples


MAX_CHECKS = 16  # Bound exceptional work per inspection.


def _project(points, camera):
    _, k, rotation, eye = camera
    xyz = (points-eye) @ rotation
    xy = (xyz @ k.T)[:, :2]/np.where(xyz[:, 2:] > 0, xyz[:, 2:], 1.)
    return xy, xyz[:, 2]


def _single_returns(queries, fixed):
    """A lone fixed-camera ray rejected by the adjacent-pixel filter.

    A known edge or a cluster cannot be reinterpreted by this check.
    """
    seen = np.zeros(len(queries), bool)
    for (raw, params), camera in fixed:
        xy, z = _project(queries, camera)
        uv = np.rint(xy).astype(int)
        inside = ((uv >= 0) & (uv < raw.shape[::-1]) & (abs(xy-uv) < .01)).all(axis=1)
        ids = np.flatnonzero(inside & (z > 0))
        x, y = uv[ids].T
        same = abs(raw[y, x]*1000-z[ids]) <= .05
        if (same & np.isfinite(camera[0][y, x])).any():
            return False
        if params.get('arm_depth_m') is not None:
            robot = params['arm_depth_m'][y, x]
            same &= ~(np.isfinite(robot) & (abs(robot*1000-z[ids]) <= .5))
        seen[ids] |= same
    return seen.all()


def _facet(point, uv, index, xyz, anchors):
    """Require a measured 3x3 patch, then follow only its connected inliers."""
    u, v = uv
    if not (1 <= u < index.shape[1]-1 and 1 <= v < index.shape[0]-1):
        return False
    ids = index[v-1:v+2, u-1:u+2]
    if (ids < 0).any():
        return False
    patch = xyz[ids.ravel()]
    center = patch.mean(axis=0)
    _, span, axes = np.linalg.svd(patch-center, full_matrices=False)
    normal = axes[-1]
    if span[1] < .5 or span[2] > .05 or abs((point-center) @ normal) > .05:
        return False
    reference = anchors[abs((anchors-center) @ normal) <= .05]
    if len(reference) < 3:
        return False

    # No gap fill, no jumps along a nearly edge-on plane. Split on both
    # holes and excessive 3D spacing between adjacent image pixels.
    connected = index >= 0
    connected[connected] = abs((xyz[index[connected]]-center) @ normal) <= .05
    for a, b in ((np.s_[:-1, :], np.s_[1:, :]), (np.s_[:, :-1], np.s_[:, 1:])):
        i, j = np.nonzero(connected[a] & connected[b])
        gap = np.linalg.norm(xyz[index[a][i, j]]-xyz[index[b][i, j]], axis=1) > 2.5
        connected[a][i[gap], j[gap]] = connected[b][i[gap], j[gap]] = False
    labels, _ = ndimage.label(connected)
    label = labels[v, u]
    if not label or not (labels[v-1:v+2, u-1:u+2] == label).all():
        return False
    tree = cKDTree(xyz[index[labels == label]])
    supported = spatial_samples(reference[tree.query(reference)[0] <= 1.5])
    # Three spatially independent, non-collinear original target samples.
    return (len(supported) >= 3 and
            np.linalg.svd(supported-supported.mean(axis=0), compute_uv=False)[1] >= 2.5)


def confirmed(queries, prior, fixed, extra):
    """Fail closed on groups, repeated views or missing rays."""
    if not _single_returns(queries, fixed):
        return False
    previous = cKDTree(np.vstack((prior.points, prior.obstacles)))
    if (previous.query(queries, k=2)[0][:, 1] <= 5.).any():
        return False
    old_eyes = np.array([camera[3] for _, camera in fixed])
    verified = np.zeros(len(queries), bool)
    for camera, samples, pixels, accepted in extra:
        if np.linalg.norm(old_eyes-camera[3], axis=1).min() < 30.:
            continue
        xy, z = _project(queries, camera)
        index = np.full(pixels.shape, -1, np.int32)
        index[pixels] = np.where(accepted, np.arange(len(accepted)), -1)
        for i in np.flatnonzero(~verified & (z > 0)):
            verified[i] = _facet(queries[i], np.rint(xy[i]).astype(int), index, samples.T, prior.points)
        if verified.all():
            return True
    return False
