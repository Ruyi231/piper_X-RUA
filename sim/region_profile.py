"""World-mm statistics of measured surfaces, without completing hidden geometry."""
import numpy as np

from .perception import Segment, VisionError


_MAX_SAMPLES = 512
_BAND_MM = 10.
_CELL_MM = 1.5  # Same scale as local fusion; repeated views do not add coverage.
_MIN_VOXELS = 65
_MIN_BAND_CELLS = 16
_MIN_WIDTH_MM = 8.


def _stats(points):
    if not len(points):
        return dict(count=0, min_mm=None, max_mm=None, span_mm=None, median_mm=None)
    low, high = points.min(axis=0), points.max(axis=0)
    return dict(count=len(points), min_mm=low.tolist(), max_mm=high.tolist(),
                span_mm=(high-low).tolist(), median_mm=np.median(points, axis=0).tolist())


def _voxel_indices(offsets, pitch):
    cells = np.floor(offsets/pitch).astype(np.int64)
    keys = np.ravel_multi_index(cells.T, cells.max(axis=0)+1)
    return np.unique(keys, return_index=True)[1]


def _samples(points):
    """One actual return per cell, with global extrema reserved outside the grid."""
    if not len(points):
        return [], 0
    # Canonical tie breaking for fused clouds in different camera/pixel orders.
    points = points[np.lexsort(points.T[::-1])]
    offsets = points-points.min(axis=0)
    pitch = _CELL_MM
    keep = _voxel_indices(offsets, pitch)
    occupied = len(keep)
    if len(points) <= _MAX_SAMPLES:
        return points.tolist(), occupied
    extrema = np.unique(np.r_[points.argmin(axis=0), points.argmax(axis=0)])
    while len(keep)+len(extrema) > _MAX_SAMPLES:
        pitch *= 1.25
        keep = _voxel_indices(offsets, pitch)
    return points[np.union1d(keep, extrema)].tolist(), occupied


def _section_width(points):
    """Robust transverse spread in XY, independent of sampling density and yaw."""
    xy = points[:, :2]
    cells = np.unique(np.floor((xy-xy.min(axis=0))/_CELL_MM), axis=0)
    if len(cells) < _MIN_BAND_CELLS:
        return 0.
    centered = (cells-cells.mean(axis=0))*_CELL_MM
    _, axes = np.linalg.eigh(centered.T @ centered)
    return float(np.ptp(np.percentile(centered @ axes[:, 0], [5, 95])))


def summarize_patch(points, anchor):
    """Metric samples near a click; spans are not object or grasp dimensions."""
    from .local_fusion import PATCH_RADIUS_MM
    samples, _ = _samples(points)
    return dict(scope='visible_patch', instance_confirmed=False, reason='ambiguous_instance',
                radius_mm=PATCH_RADIUS_MM, anchor_mm=anchor.tolist(), **_stats(points),
                points_mm=samples, low_evidence=True, bands=[])


def summarize(segment: Segment, anchor: np.ndarray) -> dict:
    """Describe finite returns. Bands are (lower, upper] relative to the support.

    Quality is a coverage heuristic, not a probability or a grasp check. A single
    broad band (including a visible top) suffices even if other bands show one wall.
    """
    anchor = np.asarray(anchor, dtype=float)
    support, rim = float(segment.support_mm), float(segment.rim_mm)
    if anchor.shape != (3,) or not np.isfinite(anchor).all() or not np.isfinite([support, rim]).all():
        raise VisionError('锚点或支撑面高度无效', 'INSUFFICIENT_POINTS')
    points = np.asarray(segment.points, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    stats = _stats(points)
    samples, occupied = _samples(points)
    levels = np.ceil((points[:, 2]-support)/_BAND_MM)
    bands = []
    best_width = 0.
    for level in np.unique(levels):
        band = points[levels == level]
        upper = float(support+level*_BAND_MM)
        bands.append(dict(z_range_mm=[upper-_BAND_MM, upper], **_stats(band)))
        best_width = max(best_width, _section_width(band))

    reasons = []
    if occupied < _MIN_VOXELS:
        reasons.append('sparse_voxels')
    if best_width < _MIN_WIDTH_MM:
        reasons.append('weak_cross_section')
    quality = dict(cell_mm=_CELL_MM, occupied_voxels=occupied, min_voxels=_MIN_VOXELS,
                   min_band_xy_cells=_MIN_BAND_CELLS, best_band_width_mm=best_width,
                   min_band_width_mm=_MIN_WIDTH_MM, reasons=reasons)
    return dict(**stats, anchor_mm=anchor.tolist(), support_mm=support, rim_mm=rim,
                height_mm=stats['max_mm'][2]-support if len(points) else None,
                bands=bands, points_mm=samples, quality=quality, low_evidence=bool(reasons))
