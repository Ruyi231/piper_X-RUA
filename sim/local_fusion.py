"""Local fusion of calibrated optical depths, without filling unobserved space."""
from dataclasses import dataclass

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from . import facet_evidence
from .perception import MAX_HEIGHT, MAX_SPAN, Segment, VisionError, _support


class _AmbiguousInstance(VisionError):
    """Views agree about surfaces, not about which instance owns them."""


@dataclass
class Fusion:
    points: np.ndarray
    segment: Segment | None
    view_counts: list[int]
    target_counts: list[int]
    voxel_mm: float
    wrist_points: np.ndarray
    patch: np.ndarray | None = None
    confirmed_rays_mm: np.ndarray | None = None


# Leave room to detect an oversized component even for a click at its edge.
_EXTENT = MAX_SPAN + 10.
PATCH_RADIUS_MM = 25.


def _samples(depth, camera, anchor):
    """Return 3×N local samples, their pixel mask and a clean depth view."""
    k = np.asarray(camera['K'], float)
    pose = np.asarray(camera['T_world_cam'], float)
    rotation, eye = pose[:3, :3], pose[:3, 3]*1000
    valid = np.isfinite(depth) & (depth > 0)
    arm = camera.get('arm_depth_m')
    if arm is not None:
        with np.errstate(invalid='ignore'):
            valid &= ~(np.isfinite(arm) & (np.abs(depth-arm) <= .0005))
    clean = np.where(valid, depth, np.nan)
    # A single adjacent return suffices, including along a one-pixel handle.
    close = np.abs(np.diff(clean, axis=0)) <= .006
    keep = np.zeros_like(valid)
    keep[1:] |= close
    keep[:-1] |= close
    close = np.abs(np.diff(clean, axis=1)) <= .006
    keep[:, 1:] |= close
    keep[:, :-1] |= close
    clean[~keep] = np.nan

    # Separable pinhole rays. Work axis by axis to avoid allocating full
    # pixel-coordinate, optical XYZ and transformed Nx3 arrays per camera.
    v, u = np.ogrid[:depth.shape[0], :depth.shape[1]]
    x = (u-k[0, 2])/k[0, 0]
    y = (v-k[1, 2])/k[1, 1]
    xyz = [(x*r[0]+y*r[1]+r[2]) * clean * 1000 + t for r, t in zip(rotation, eye)]
    local = (abs(xyz[0]-anchor[0]) <= _EXTENT) & (abs(xyz[1]-anchor[1]) <= _EXTENT)
    local &= (xyz[2] >= -5) & (xyz[2] <= MAX_HEIGHT+5)
    return np.stack([a[local] for a in xyz]), local, (clean, k, rotation, eye)


def _contradictions(points, view):
    """Only free space contradicts a return. A nearer surface may occlude it."""
    depth, k, rotation, eye = view
    x, y, z = ((points-eye) @ rotation).T
    h, w = depth.shape
    front = np.flatnonzero(z > 0)
    u = x[front]*k[0, 0]/z[front] + k[0, 2]
    v = y[front]*k[1, 1]/z[front] + k[1, 2]
    inside = (u >= 0) & (u < w-1) & (v >= 0) & (v < h-1)
    ix = front[inside]
    u, v = u[inside].astype(int), v[inside].astype(int)
    # Require all four rays to see farther: neither missing data nor a
    # silhouette discontinuity is evidence against fine foreground geometry.
    near = np.minimum(np.minimum(depth[v, u], depth[v+1, u]),
                      np.minimum(depth[v, u+1], depth[v+1, u+1]))
    return ix[near*1000 > z[ix]+3.]


def _voxelize(samples, pitch):
    # Sparse linear keys, not a full fine-resolution 3-D volume. Keep the
    # inverse map for exact per-view provenance and the original head mask.
    cells = np.floor(samples/pitch).astype(np.int64)
    cells -= cells.min(axis=1, keepdims=True)
    keys = np.ravel_multi_index(cells, cells.max(axis=1)+1, order='F')
    _, index, counts = np.unique(keys, return_inverse=True, return_counts=True)
    points = np.column_stack([np.bincount(index, weights=a)/counts for a in samples])
    return points, index


def _component(points, anchor, support, prior, conflicts, voxel_mm):
    elevated = points[:, 2] > support+3
    indices = np.flatnonzero(elevated & ~conflicts)
    cloud = points[indices]
    if not len(cloud):
        raise VisionError('局部没有有效目标表面', 'SEGMENTATION_FAILED')
    distance = np.sum((cloud-anchor)**2, axis=1)
    seed = distance.argmin()
    if distance[seed] > 5**2:
        raise VisionError('锚点附近缺少一致的深度证据', 'SEGMENTATION_FAILED')

    # Connect on a separate metric grid, never finer than the sample spacing.
    # Keep the grid world-aligned when adding views. No dilation or hole fill.
    pitch = max(2.5, voxel_mm)
    cells = np.floor(cloud/pitch+1e-8).astype(int)
    origin = cells.min(axis=0)
    cells -= origin
    volume = np.zeros(cells.max(axis=0)+1, bool)
    volume[tuple(cells.T)] = True
    labels, _ = ndimage.label(volume, np.ones((3, 3, 3)))
    label = labels[tuple(cells[seed])]
    target = np.zeros(len(points), bool)
    target[indices] = labels[tuple(cells.T)] == label
    obj = points[target]
    span = np.ptp(obj[:, :2], axis=0)
    top = obj[:, 2].max()
    # Avoid treating a whole raised enclosure or low platform as a target.
    broad = span.min() > 100 and (prior is None or support > 1 or top-support < 10)
    if len(obj) < 25 or span.max() > MAX_SPAN or top > MAX_HEIGHT or broad:
        raise VisionError('局部目标证据不足或连通范围过大', 'SEGMENTATION_FAILED')

    if prior is not None:
        # A coarse label is evidence, never a source of additional points.
        # In particular, a newly visible bridge to a known wall is ambiguous.
        bins = np.floor(prior.points/pitch+1e-8).astype(int)-origin
        inside = ((bins >= 0) & (bins < volume.shape)).all(axis=1)
        if not (labels[tuple(bins[inside].T)] == label).any():
            raise _AmbiguousInstance('融合目标与初始分割或障碍物冲突', 'SEGMENTATION_FAILED')
        # The voxel diagonal bounds *every* same-cell overlap. Also check
        # across cell boundaries: rotating the camera or a sub-mm depth step
        # must not make a disputed return disappear from the comparison.
        reach = np.sqrt(3.)*pitch
        near = prior.obstacles
        near = near[((near >= obj.min(0)-reach) & (near <= obj.max(0)+reach)).all(axis=1)]
        if len(near):
            near = near[cKDTree(obj).query(near, distance_upper_bound=reach)[0] <= reach]
        return target, near
    return target, ()


def _rim(obstacles, anchor, support):
    """Match the coarse segment's enclosing horizontal band test."""
    rim = support
    if support > 1:
        levels, counts = np.unique(np.rint(obstacles[:, 2]), return_counts=True)
        for level in levels[(counts >= 40) & (levels > support)]:
            band = obstacles[abs(obstacles[:, 2]-level) < 1., :2]-anchor[:2]
            angles = np.arctan2(band[:, 1], band[:, 0])
            sectors = np.histogram(angles, 12, (-np.pi, np.pi))[0]
            if np.ptp(band, axis=0).min() >= 65 and np.count_nonzero(sectors >= 2) >= 7:
                rim = float(level)
    return rim


def fuse(views, anchor_mm, segment=None, *, voxel_mm=1.5, allow_patch=False) -> Fusion:
    """Fuse head, side and optional wrist views in world mm, in input order.

    Each pair contains optical depth (m) and K/T_world_cam, optionally with
    arm_depth_m. Counts refer to pixels contributing to surviving voxels,
    not unique voxels. Segment.mask is aligned to the first input image.
    """
    anchor = np.asarray(anchor_mm, float)
    if anchor.shape != (3,) or not np.isfinite(anchor).all() or not 4 < anchor[2] < MAX_HEIGHT:
        raise VisionError('锚点不在可分离的物体上', 'SEGMENTATION_FAILED')
    if not np.isfinite(voxel_mm) or voxel_mm <= 0:
        raise ValueError('voxel_mm must be finite and positive')
    views = list(views)
    samples, cameras, masks = [], [], []
    for depth, params in views:
        xyz, pixels, view = _samples(depth, params, anchor)
        masks.append(pixels)
        samples.append(xyz)
        cameras.append(view)
    sizes = [a.shape[1] for a in samples]
    if not any(sizes):
        raise VisionError('没有有效局部深度', 'SEGMENTATION_FAILED')
    points, index = _voxelize(np.concatenate(samples, axis=1), voxel_mm)
    by_view = np.split(index, np.cumsum(sizes)[:-1])
    conflicts = np.zeros(len(points), bool)
    if len(cameras) > 1:
        for camera, own in zip(cameras, by_view):
            check = (points[:, 2] > 3) & ~conflicts
            check[own] = False
            ids = np.flatnonzero(check)
            conflicts[ids[_contradictions(points[ids], camera)]] = True
        # Do not silently choose the farther of two incompatible surfaces.
        near = (np.abs(points[:, :2]-anchor[:2]) < 12).all(axis=1) & (points[:, 2] > 3)
        if np.count_nonzero(conflicts & near) > max(5, .10*near.sum()):
            raise VisionError('锚点附近多视角深度矛盾', 'SEGMENTATION_FAILED')

    support = segment.support_mm if segment is not None else _support(points[~conflicts], anchor, 0.)
    if anchor[2] <= support+3:
        raise VisionError('锚点落在支撑面上', 'SEGMENTATION_FAILED')
    patch = confirmed = None
    try:
        target, disputed = _component(points, anchor, support, segment, conflicts, voxel_mm)
        if len(disputed):
            extra = ((cameras[i], samples[i], masks[i], target[by_view[i]]) for i in range(2, len(views)))
            if (not allow_patch or len(views) < 3 or len(disputed) > facet_evidence.MAX_CHECKS or
                    any(len(_contradictions(disputed, cam)) for cam in cameras) or
                    not facet_evidence.confirmed(disputed, segment, list(zip(views[:2], cameras[:2])), extra)):
                raise _AmbiguousInstance('融合目标与障碍物冲突', 'SEGMENTATION_FAILED')
            confirmed = disputed
    except _AmbiguousInstance:
        if not allow_patch:
            raise
        # Analysis only: do not assign these measurements to an object, infer
        # a support plane, remove walls or turn them into an automatic grasp.
        target = (~conflicts & (points[:, 2] > support+3) &
                  (np.linalg.norm(points-anchor, axis=1) <= PATCH_RADIUS_MM))
        if target.sum() < 25:
            raise VisionError('锚点可见表面不足', 'INSUFFICIENT_POINTS')
        patch, refined = points[target], None
    else:
        obstacles = points[~target & ~conflicts & (points[:, 2] > support+3)]
        rim = segment.rim_mm if segment is not None else _rim(obstacles, anchor, support)
        mask = np.zeros_like(masks[0])
        mask[masks[0]] = target[by_view[0]]
        refined = Segment(points[target], mask, support, rim, obstacles)
    view_counts = [len(i)-int(np.count_nonzero(conflicts[i])) for i in by_view]
    target_counts = [int(np.count_nonzero(target[i])) for i in by_view]
    # Preserve local obstacles, not just target points, for later clearance tests.
    wrist = np.zeros(len(points), bool)
    for indices in by_view[2:]:
        wrist[indices] = True
    return Fusion(points[~conflicts], refined, view_counts, target_counts, float(voxel_mm),
                  points[wrist & ~conflicts], patch, confirmed)
