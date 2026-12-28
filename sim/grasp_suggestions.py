"""Optional world-mm pose hypotheses for a single measured region, not a motion plan."""
import numpy as np

from . import grasp_planner, local_grasps
from .perception import Segment


def _diverse(options):
    """Keep the planner's order within each pass, ignoring gap-only variants."""
    if not options:
        return
    xyz = np.stack([g.xyz for g in options])
    rotations = np.stack([g.rotation.as_matrix() for g in options])
    jaws, approach = rotations[:, :, 1], rotations[:, :, 2]
    chosen = []
    # Cover new locations, closing axes and approaches before mixing them.
    # Reversing both fingers is equivalent, reversing the approach is not.
    for coverage, angle in ((True, 20.), (False, 5.)):
        cosine = np.cos(np.deg2rad(angle))
        for i, option in enumerate(options):
            near = np.linalg.norm(xyz[chosen]-xyz[i], axis=1) <= 4.
            parallel = abs(jaws[chosen] @ jaws[i]) >= cosine
            aligned = approach[chosen] @ approach[i] >= cosine
            if coverage:
                redundant = near.any() and parallel.any() and aligned.any()
            else:
                redundant = (near & parallel & aligned).any()
            if redundant:
                continue
            chosen.append(i)
            yield option
            if len(chosen) == 8:
                return


def suggest(segment: Segment | None, geometry: dict) -> list[dict]:
    """Use the exact Segment passed to region_profile.summarize on this frame.

    The profile gates coverage only. Never reconstruct a target or obstacles
    from the bounded sample list, its extrema, or an ambiguous wrist patch.
    """
    if (segment is None or not geometry or geometry.get('low_evidence') is not False
            or geometry.get('scope') == 'visible_patch' or geometry.get('instance_confirmed') is False):
        return []
    points = segment.points
    if (np.shape(points)[1:] != (3,) or np.shape(segment.obstacles)[1:] != (3,)
            or not len(points) or len(points) != geometry.get('count')
            or segment.support_mm != geometry.get('support_mm') or segment.rim_mm != geometry.get('rim_mm')
            or not np.isfinite(points).all() or not np.isfinite(segment.obstacles).all()
            or not np.array_equal(points.min(0), geometry.get('min_mm'))
            or not np.array_equal(points.max(0), geometry.get('max_mm'))):
        return []
    try:
        # propose adds the target to the obstacle cloud for its swept-volume test.
        options = local_grasps.propose(segment, segment.obstacles)
        # A broad silhouette alone need not support the width at the actual pads.
        supported = [g for g in options if grasp_planner.closing_risk(points, g) is None]
    except (ValueError, np.linalg.LinAlgError, FloatingPointError):
        # Includes VisionError (no grasp/clearance) and degenerate geometric fits.
        return []
    return [dict(xyz_mm=g.xyz.tolist(), rpy_deg=g.rpy.tolist(), opening_mm=float(g.opening_mm),
                 expected_width_mm=float(g.width)) for g in _diverse(supported)]
