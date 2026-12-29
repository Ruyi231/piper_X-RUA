"""Legacy HTTP adapter for callers explicitly using the old grasp service."""
import numpy as np

from . import grasp_planner as planner
from .perception import Segment, VisionError
from .surface_grasps import LocalCandidate, _occupied, _screen, _sections, _seeds, _shortlist


def _handle(points, ring):
    if ring is None:
        raise VisionError('未识别到连续杯沿，不能确认杯把')
    delta = points[:, :2]-ring.center
    outside = (np.linalg.norm(delta, axis=1) > ring.radius+4) & (points[:, 2] <= ring.height+2)
    delta = delta[outside]
    if len(delta) < 25 or np.ptp(points[outside, 2]) < 12:
        raise VisionError('杯把点云不完整')
    outward = delta.mean(0)
    if np.linalg.norm(outward) < ring.radius:
        raise VisionError('无法分离单侧杯把')
    outward /= np.linalg.norm(outward)
    reach = delta @ outward
    end = np.percentile(reach, 98)
    lateral = delta @ np.array([-outward[1], outward[0]])
    if end-ring.radius < 15 or np.percentile(reach, 1) < ring.radius-3 or np.ptp(lateral) > 24:
        raise VisionError('杯把与杯身之间没有可靠的指垫净空')
    tip = points[outside][reach > end-7]
    yaw = np.degrees(np.arctan2(outward[1], outward[0]))
    target = ring.center + outward*(end+np.percentile(reach[reach > end-7], 2))/2
    return tip, ring.center, target, [yaw, yaw-8, yaw+8], np.percentile(tip[:, 2], [50, 30, 70])


def propose(segment: Segment, obstacles_mm, part='auto', strategy='auto', *,
            keep_upright=False) -> list[planner.Candidate]:
    """Rank local candidates; obstacles_mm includes the target but neither arm."""
    points = segment.points
    top = float(np.percentile(points[:, 2], 99.5))
    ring = planner.ring_profile(points, segment.support_mm)
    if ring and ring.loaded and not keep_upright:
        raise VisionError('检测到突出物，搬运时必须保持直立', 'SEGMENTATION_FAILED')
    seeds = []
    if part in ('auto', 'body'):
        if ring:
            radial = np.linalg.norm(points[:, :2]-ring.center, axis=1)
            patch = points[(radial <= ring.radius+1) & (points[:, 2] <= ring.height+2)]
            body = _sections(patch, segment.support_mm, center=ring.center, top=ring.height)
        else:
            body = _sections(points, segment.support_mm, top=top)
        seeds.extend(_seeds(body, 'body', strategy, segment, top, diameter=2*ring.radius if ring else 0,
                            reference_z=ring.height if ring else None, loaded=bool(ring and ring.loaded)))
    if part == 'handle' or (part == 'auto' and ring):
        try:
            handle = _handle(points, ring)
        except VisionError:
            if part == 'handle':
                raise
        else:
            seeds.extend(_seeds(handle, 'handle', strategy, segment, top, exclusion=ring.radius,
                                reference_z=ring.height, loaded=ring.loaded))
    cloud = _occupied(np.vstack((points, obstacles_mm)), segment.support_mm)
    options = _shortlist(_screen(seeds, cloud))
    if not options:
        raise VisionError('没有满足开度、对夹支撑和接近净空的候选姿态', 'GRIPPER_CLEARANCE')
    return options
