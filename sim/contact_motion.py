"""Geometric preflight for a measured, Agent-authored contact stroke. No scene lookup."""
import numpy as np

from shared.guarded_contact import ContactLimits
from shared.schemas import GuardedMove, Waypoint
from .ik_solver import pose
from .perception import VisionError


def _pad_sweep(data, arm, aim, direction, length):
    """Check a translated *individual* pad box, not just the TCP or the open jaw gap."""
    for number in (1, 2):
        pad = data.geom(f'{arm}_pad{number}')
        axes = pad.xmat.reshape(3, 3)
        origin = (aim-pad.xpos*1000) @ axes
        velocity = direction @ axes
        extent = data.model.geom_size[pad.id]*1000 + 3.  # RGB-D registration allowance
        # Segment / box slab intersection in the local frame of this pad.
        lo, hi = 0., length
        for x, v, r in zip(origin, velocity, extent):
            if abs(v) < 1e-8:
                if abs(x) > r:
                    break
                continue
            t1, t2 = (x-r)/v, (x+r)/v
            lo, hi = max(lo, min(t1, t2)), min(hi, max(t1, t2))
            if lo > hi:
                break
        else:
            return True
    return False


def stroke(data, arm, action, world):
    tip, rotation = pose(data, arm)
    start = tip*1000
    aim = np.asarray(action.surface_xyz_mm)
    end = np.asarray(action.target_xyz_mm)
    if len(world.tree.query_ball_point(aim/1000, .008)) < 5:
        raise VisionError('接触面缺少同帧可见深度证据', 'INSUFFICIENT_POINTS')
    if isinstance(action, GuardedMove):
        delta = end-start
        length = np.linalg.norm(delta)
        if not 3. <= length <= 200. or action.retract_mm > length+.1:
            raise VisionError('接触行程须在 3–200 mm 内，撤离不得超过来程', 'INVALID_REQUEST')
        direction = delta/length
        if not _pad_sweep(data, arm, aim, direction, length):
            raise VisionError('选定表面不在指垫扫掠路径内', 'GRIPPER_CLEARANCE')
        release = end-direction*min(action.retract_mm, length)
        limits = ContactLimits(action.surface_xyz_mm, action.contact_radius_mm, action.force_limit_n)
        # The exemption stays fixed in world space even if the load moves.
        zone = (aim/1000, None, limits.radius_mm/1000)
    else:
        from .legacy_contact import legacy_limits
        release, extent = legacy_limits(data, arm, action, start, rotation, aim, end)
        zone = (aim/1000, np.eye(3), extent)
        limits = ContactLimits(action.surface_xyz_mm, 47., 12., debounce_s=.010)
    # An explicit orientation selects the strict rotational tolerance in Mink.
    rpy = rotation.as_euler('xyz', degrees=True)
    points = [Waypoint(xyz_mm=xyz, rpy_deg=rpy) for xyz in (end, release)]
    return points, world.guard(data.model, arm, zone), limits
