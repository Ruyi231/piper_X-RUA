"""Compatibility for old vertical push/press requests; never infer these for Agent paths."""
import numpy as np

from .ik_solver import arm_slice
from .perception import VisionError


def legacy_limits(data, arm, action, start, rotation, aim, end):
    travel = end-start
    fingers = arm_slice(data.model, arm).stop
    gap = (data.qpos[fingers]-data.qpos[fingers+1])*1000
    if gap > 6.1 or rotation.as_matrix()[2, 2] < .995:
        raise VisionError('推按前须收拢空爪至 0–6 mm 并竖直对准', 'GRIPPER_CLEARANCE')
    if action.type == 'press':
        if (np.linalg.norm(travel[:2]) > 1. or np.linalg.norm(end[:2]-aim[:2]) > 12.
                or not 12. <= start[2]-aim[2] <= 70. or not -4. <= end[2]-aim[2] <= 9.):
            raise VisionError('按压须从可见表面正上方短程下压', 'INVALID_REQUEST')
        release = start
        extent = [.025, .025, .008]
    else:
        distance = np.linalg.norm(travel[:2])
        if not 10 <= distance <= 200 or abs(travel[2]) > 1.:
            raise VisionError('水平推程须在 10–200 mm 内', 'INVALID_REQUEST')
        direction = travel/distance
        along = (aim[:2]-start[:2]) @ direction[:2]
        if (not 8. <= along <= min(distance, 75.) or not -1. <= aim[2]-start[2] <= 14. or
                np.linalg.norm(aim[:2]-start[:2]-along*direction[:2]) > 14.):
            raise VisionError('推程未对准可见接触面', 'INVALID_REQUEST')
        release = end-direction*min(18., distance*.5)
        extent = [.042, .042, .025]
    return release, np.array(extent)


def legacy_capabilities(model, fixtures):
    """Old commands are fixture-only. Derive permitted axes on reset, not from a scene ID."""
    import mujoco as mj
    modes = set()
    for body in fixtures:
        j = model.body_jntadr[body]
        if j < 0:
            continue
        if model.jnt_type[j] == mj.mjtJoint.mjJNT_FREE:
            modes.add('push')
        elif model.jnt_type[j] == mj.mjtJoint.mjJNT_SLIDE:
            modes.add('press' if abs(model.jnt_axis[j, 2]) > .995 else 'push')
    return frozenset(modes)
