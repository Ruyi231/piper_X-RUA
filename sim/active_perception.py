"""Bounded wrist inspection. Only camera calibration, robot FK and measured surfaces.

An inspection is an admitted, contact-free PD round trip. Extra agent-requested evidence
lives only on its revalidated frame. Grasp execution is a separate, later commit point.
"""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import uniform_filter
from scipy.spatial.transform import Rotation

from shared.schemas import Arc, Linear, SkillProgress
from . import frame_guard, grasp_planner, perception
from .ik_solver import pose
from .motion_program import _execute, _prepare
from .perception import VisionError


@dataclass
class Survey:
    uv: tuple
    anchor: np.ndarray
    segment: perception.Segment | None
    reason: str | None


def assess(req, views):
    if not views:
        raise VisionError('观察帧已失效', 'STALE_FRAME')
    uv = frame_guard.register(views, req.target_uv)
    frame_guard.register(views, req.destination_uv, destination=True)
    head, side = (perception.point_cloud(*view) for view in views[:2])
    u, v = uv
    anchor = head[v, u]
    if not np.isfinite(anchor).all() or not 4 < anchor[2] < perception.MAX_HEIGHT:
        raise VisionError('请选可见目标表面', 'SEGMENTATION_FAILED')
    x, y = req.destination_uv
    floor = head[y-2:y+3, x-2:x+3]
    if (not np.isfinite(floor).all() or np.ptp(floor[..., 2]) > 4 or
            not -2 <= head[y, x, 2] <= perception.MAX_SUPPORT or
            np.linalg.norm(head[y, x, :2]-anchor[:2]) < 60):
        raise VisionError('落点不是独立可见的平面', 'INVALID_DESTINATION')
    try:
        segment = perception.segment(head, uv, side=side)
    except VisionError as exc:
        if exc.code != 'SEGMENTATION_FAILED':
            raise
        return Survey(uv, anchor, None, 'uncertain_segment')
    z, params = views[0]
    pitch = z[v, u]*1000/abs(params['K'][0][0])
    span = np.ptp(segment.points[:, :2], axis=0).min()
    reason = None
    if req.scan == 'always':
        reason = 'requested'
    elif req.grasp_part == 'handle':
        reason = 'fine_part'
    # Below ~4.5 samples across an 8 mm feature the head alone is unreliable.
    elif pitch > 1.77 or span/pitch < 15 or segment.mask.sum() < 150:
        reason = 'sparse'
    elif segment.rim_mm > segment.support_mm+5:
        reason = 'occlusion'
    elif req.scan == 'auto':
        # A dense lid can conceal a narrower wall or an overhanging shoulder.
        # Check the preferred pose before spending time on whole-path IK.
        try:
            preferred = grasp_planner.candidates(segment.points, req.grasp_part, req.strategy, segment=segment)[0]
        except VisionError as exc:
            if exc.code not in ('NO_GRASP', 'GRIPPER_CLEARANCE'):
                raise
            reason = exc.code
        else:
            reason = grasp_planner.closing_risk(segment.points, preferred)
    return Survey(uv, anchor, segment, reason)


def _poses(data, arm, survey):
    """Solve a hand-eye offset for an unobstructed ray below the finger tips."""
    tcp, rot = pose(data, arm)
    cam = data.cam(arm+'_wrist')
    mount = rot.inv().apply(cam.xpos-tcp)*1000
    axes = rot.inv().as_matrix() @ cam.xmat.reshape(3, 3)
    focus = survey.anchor.copy()
    if survey.segment is not None:
        p = survey.segment.points
        focus[:2] = np.median(p[:, :2], axis=0)
        focus[2] = np.percentile(p[:, 2], 95)
    # Two azimuths plus lateral parallax. Keep the TCP well above the
    # highest visible surface, rather than driving the camera to the click.
    for yaw, offset in ((15., 28.), (0., 38.), (9., 20.)):
        pair = []
        for sign in (-1, 1):
            orientation = Rotation.from_euler('z', sign*yaw, degrees=True)
            ray = axes @ np.array([-sign*offset, -48., -205.])
            xyz = focus-orientation.apply(mount+ray)
            pair.append((xyz, [0., 0., sign*yaw]))
        pair.sort(key=lambda p: np.linalg.norm(p[0]-tcp*1000))
        yield [Arc(type='move_arc', target_xyz_mm=pair[0][0], target_rpy_deg=pair[0][1], clearance_mm=25),
               Linear(type='move_linear', target_xyz_mm=pair[1][0], target_rpy_deg=pair[1][1]),
               Arc(type='move_arc', target_xyz_mm=tcp*1000, target_rpy_deg=rot.as_euler('xyz', degrees=True),
                   clearance_mm=25)]


def plan_inspection(robot, req, survey, cancel):
    data = robot.data
    arms = ['left', 'right'] if req.arm == 'auto' else [req.arm]
    if any(robot._grasp_contact(data, a) for a in ('left', 'right')):
        raise VisionError('夹爪已有负载，不能主动观察', 'BUSY')
    arms.sort(key=lambda a: np.linalg.norm(pose(data, a)[0]*1000-survey.anchor))
    for arm in arms:
        for actions in _poses(data, arm, survey):
            stages, _, error = _prepare(robot, data, arm, actions, cancel, protect=True)
            if stages:
                for step, name in zip(stages, ('inspect', 'inspect', 'scan_return')):
                    step.name = name
                return stages
    raise VisionError('观察路径预检失败：'+error.message, error.code)


def check_scene(before, latest, survey, destination):
    if frame_guard.changed(before, latest, survey.uv, destination):
        raise VisionError('观察期间目标或落点变化，不使用旧点云', 'STALE_FRAME')
    # A surface hidden in the head image may be visible only from the side.
    # Compare after returning to the starting pose, not during the wrist sweep.
    a, camera = before[1]
    b, other = latest[1]
    if a.shape != b.shape or any(not np.allclose(camera[k], other[k], atol=1e-6, rtol=0)
                                 for k in ('K', 'T_world_cam')):
        raise VisionError('侧面相机标定变化', 'STALE_FRAME')
    change = (np.isfinite(a) != np.isfinite(b)) | (abs(a-b) > .005)
    if change.any() and uniform_filter(change.astype(np.float32), size=5).max() >= .8:
        raise VisionError('侧面深度发生变化，丢弃局部点云', 'STALE_FRAME')


def _round_trip(robot, live, req, survey, views, refresh, capture, cancel, result):
    stages = plan_inspection(robot, req, survey, cancel)
    arm = stages[0].arm
    report = result.inspection
    report.update(arm=arm, views=[], motion_s=round(sum(s.command.report.duration_s for s in stages), 3))
    samples = []

    def expose(name):
        if cancel.is_set():
            raise InterruptedError
        depth, params = capture(name)
        origin = np.asarray(params['T_world_cam'])[:3, 3]*1000
        report['views'].append(dict(camera=name, origin_mm=origin.round(2).tolist(),
                                    range_mm=round(float(np.linalg.norm(survey.anchor-origin)), 2)))
        samples.append((depth, params))

    for name in ('head_overview', 'table_side'):
        expose(name)
    u, v = survey.uv
    depth, params = samples[0]
    if not np.isfinite(depth[v, u]) or abs(depth[v, u]-params['arm_depth_m'][v, u]) <= .0005:
        raise VisionError('目标被机械臂遮挡', 'SEGMENTATION_FAILED')
    check_scene(views[:5], latest[:5] if (latest := refresh()) else None, survey,
                getattr(req, 'destination_uv', None))

    def sample(step):
        if step.name == 'inspect':
            expose(arm+'_wrist')

    _execute(robot, live, stages, cancel, result, on_step=sample)
    if not result.ok:
        return None
    if cancel.is_set():
        raise InterruptedError
    # Recheck from the original viewpoint after the arm leaves the field.
    # Never treat an occluded region behind the moving wrist as observed.
    check_scene(views[:5], latest[:5] if (latest := refresh()) else None, survey,
                getattr(req, 'destination_uv', None))
    robot.skill_progress = SkillProgress(arm=arm, stage='fusion', index=0, count=0)
    a, b = (np.asarray(view['origin_mm']) for view in report['views'][2:])
    baseline = float(np.linalg.norm(a-b))
    report['baseline_mm'] = round(baseline, 2)
    if baseline < 30:
        raise VisionError('腕部视点基线不足，不能确认多视角几何', 'SENSOR_ERROR')
    return samples


def inspect_candidates(robot, req, views, refresh, capture, cancel, result):
    """Scan a click without imposing object segmentation or selecting a pose."""
    from .local_fusion import _samples
    uv = frame_guard.register(views, req.target_uv)
    anchor = perception.point_cloud(*views[0])[uv[1], uv[0]]
    if not np.isfinite(anchor).all() or not 4 < anchor[2] < perception.MAX_HEIGHT:
        raise VisionError('请选择可见目标表面', 'SEGMENTATION_FAILED')
    if 'wrist_points_mm' in views[0][1]:
        raise VisionError('本帧已近拍，不能重复运动', 'STALE_FRAME')
    with robot._lock:
        live = robot._live
    survey = Survey(uv, anchor, None, 'agent_requested')
    result.inspection = dict(mode='explicit', reason=survey.reason)
    samples = _round_trip(robot, live, req, survey, views, refresh, capture, cancel, result)
    if samples is None:
        return None
    frame_guard.validate_program(refresh())
    points = []
    for sample, report in zip(samples[2:], result.inspection['views'][2:]):
        xyz = _samples(*sample, anchor)[0].T
        report['points'] = len(xyz)
        report['near_anchor'] = int(np.count_nonzero(np.linalg.norm(xyz-anchor, axis=1) < 35))
        if report['near_anchor'] < 20:
            raise VisionError('腕部视点缺少选区证据', 'SEGMENTATION_FAILED')
        points.append(xyz)
    return np.vstack(points)


def inspect(robot, live, req, survey, views, refresh, capture, cancel, result):
    from .local_fusion import fuse
    samples = _round_trip(robot, live, req, survey, views, refresh, capture, cancel, result)
    if samples is None:
        return None
    report = result.inspection
    fused = fuse(samples, survey.anchor, survey.segment)
    report.update(voxel_mm=fused.voxel_mm, local_voxels=len(fused.points),
                  target_voxels=len(fused.segment.points))
    for view, count, votes in zip(report['views'], fused.view_counts, fused.target_counts):
        view.update(points=int(count), target_points=int(votes))
    if not any(n >= 20 for n in fused.target_counts[2:]):
        raise VisionError('腕部视角缺少有效目标证据', 'SEGMENTATION_FAILED')
    return fused
