"""Bounded wrist inspection. Only camera calibration, robot FK and measured surfaces.

An inspection is an admitted, contact-free PD round trip. Extra agent-requested evidence
lives only on its revalidated frame. Grasp execution is a separate, later commit point.
"""
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import uniform_filter
from scipy.spatial.transform import Rotation

from shared.schemas import Arc, Linear, SkillProgress
from . import frame_guard, perception
from .ik_solver import pose
from .kinematics import Kinematics
from .motion_program import _execute, _prepare
from .perception import VisionError


@dataclass
class Survey:
    uv: tuple
    anchor: np.ndarray
    segment: perception.Segment | None
    reason: str | None
    pitch_mm: float | None = None


def _survey(req, views, *, destination=None):
    """Register a visible surface; only the convenience skill needs a drop plane."""
    if not views:
        raise VisionError('观察帧已失效', 'STALE_FRAME')
    if req.scan != 'off' and 'wrist_points_mm' in views[0][1]:
        raise VisionError('本帧已近拍，不能重复运动', 'STALE_FRAME')
    uv = frame_guard.register(views, req.target_uv)
    if destination is not None:
        frame_guard.register(views, destination, destination=True)
    head, side = (perception.masked_cloud(*view)[0] for view in views[:2])
    u, v = uv
    anchor = head[v, u]
    if not np.isfinite(anchor).all() or not 4 < anchor[2] < perception.MAX_HEIGHT:
        raise VisionError('请选可见目标表面', 'SEGMENTATION_FAILED')
    if destination is not None:
        x, y = destination
        floor = head[y-2:y+3, x-2:x+3]
        if (not np.isfinite(floor).all() or np.ptp(floor[..., 2]) > 4 or
                not -2 <= head[y, x, 2] <= perception.MAX_SUPPORT or
                np.linalg.norm(head[y, x, :2]-anchor[:2]) < 60):
            raise VisionError('落点不是独立可见的平面', 'INVALID_DESTINATION')
    z, params = views[0]
    pitch = float(z[v, u]*1000/abs(params['K'][0][0]))
    try:
        segment = perception.segment(head, uv, side=side)
    except VisionError as exc:
        if exc.code != 'SEGMENTATION_FAILED':
            raise
        return Survey(uv, anchor, None, 'uncertain_segment', pitch)
    span = np.ptp(segment.points[:, :2], axis=0).min()
    # Agent-selected contact sections require five samples across an 8 mm
    # feature. Retain the convenience skill's existing coarse-screen threshold.
    max_pitch = 8/5 if destination is None else 1.77
    reason = None
    if req.scan == 'always':
        reason = 'requested'
    elif pitch > max_pitch or span/pitch < 15 or segment.mask.sum() < 150:
        reason = 'sparse'
    elif segment.rim_mm > segment.support_mm+5:
        reason = 'occlusion'
    return Survey(uv, anchor, segment, reason, pitch)


def analyze_region(robot, req, views, refresh, capture, cancel, result):
    """Return surface evidence, never choose a grasp, destination or handover."""
    from .region_profile import summarize, summarize_patch
    if cancel.is_set():
        raise InterruptedError
    for view in views[:2]:
        perception.calibrated_depth(view, mask='arm_depth_m')
    survey = _survey(req, views)
    geometry = summarize(survey.segment, survey.anchor) if survey.segment else None
    if not survey.reason and geometry['low_evidence']:
        survey.reason = 'low_coverage'
    report = result.inspection = dict(mode=req.scan, reason=survey.reason or 'sufficient',
                                      head_mm_per_px=round(survey.pitch_mm, 3), views=[])
    if req.view_yaw_deg is not None:
        report['view_yaw_deg'] = req.view_yaw_deg  # requested centre, not a measured wrist pose
    if req.view_yaws_deg is not None:
        report['view_yaws_deg'] = list(req.view_yaws_deg)
    fused = None
    if req.scan != 'off' and survey.reason:
        if not capture or not refresh:
            raise VisionError('缺少观察回调', 'SENSOR_ERROR')
        live = robot.motion_token()
        fused = inspect(robot, live, req, survey, views, refresh, capture, cancel, result, allow_patch=True)
        if fused is None:
            return result
        if min(fused.target_counts[2:]) < 20:
            raise VisionError('腕部双视点证据不足', 'INSUFFICIENT_POINTS')
        geometry = (summarize_patch(fused.patch, survey.anchor) if fused.patch is not None
                    else summarize(fused.segment, survey.anchor))
        frame_guard.validate_program(refresh())
    elif geometry is None:
        raise VisionError('固定视角无法分离目标', 'INSUFFICIENT_POINTS')
    if cancel.is_set():
        raise InterruptedError
    if req.suggest_grasps:
        from .grasp_suggestions import suggest
        # Never fall back to the coarse segment after an ambiguous wrist scan.
        segment = fused.segment if fused else (None if survey.reason else survey.segment)
        geometry['grasp_suggestions'] = suggest(segment, geometry)
        if cancel.is_set():
            raise InterruptedError
    report['frame_id'] = robot.bind_inspection(req.frame_id, fused.wrist_points) if fused else req.frame_id
    result.geometry = geometry
    return result


def _focus(survey):
    focus = survey.anchor.copy()
    if survey.segment is not None:
        p = survey.segment.points
        focus[:2] = np.median(p[:, :2], axis=0)
        focus[2] = np.percentile(p[:, 2], 95)
    return focus


def _poses(data, arm, survey, *, view_yaw_deg=0., view_yaws_deg=None):
    """A centre permits parallax alternatives. An ordered pair permits none."""
    tcp, rot = pose(data, arm)
    cam = data.cam(arm+'_wrist')
    mount = rot.inv().apply(cam.xpos-tcp)*1000
    axes = rot.inv().as_matrix() @ cam.xmat.reshape(3, 3)
    focus = _focus(survey)
    if view_yaws_deg is not None:
        # Zero lateral shift: the horizontal eye-to-focus direction is
        # exactly the requested bearing, not an implicit stereo centre.
        pairs = [(view_yaws_deg, 0.)]
    else:
        pairs = [((view_yaw_deg-yaw, view_yaw_deg+yaw), offset)
                 for yaw, offset in ((15., 28.), (0., 38.), (9., 20.))]
    for angles, offset in pairs:
        pair = []
        for sign, angle in zip((-1, 1), angles):
            orientation = Rotation.from_euler('z', angle, degrees=True)
            ray = axes @ np.array([-sign*offset, -48., -205.])
            xyz = focus-orientation.apply(mount+ray)
            pair.append((xyz, [0., 0., angle]))
        if view_yaws_deg is None:
            pair.sort(key=lambda p: np.linalg.norm(p[0]-tcp*1000))
        yield [Arc(type='move_arc', target_xyz_mm=pair[0][0], target_rpy_deg=pair[0][1], clearance_mm=25),
               Linear(type='move_linear', target_xyz_mm=pair[1][0], target_rpy_deg=pair[1][1]),
               Arc(type='move_arc', target_xyz_mm=tcp*1000, target_rpy_deg=rot.as_euler('xyz', degrees=True),
                   clearance_mm=25)]


def plan_inspection(robot, req, survey, cancel, views):
    context = Kinematics(robot, views)
    data = context.initial
    arms = ['left', 'right'] if req.arm == 'auto' else [req.arm]
    if context.loaded:
        raise VisionError('夹爪已有负载，不能主动观察', 'BUSY')
    arms.sort(key=lambda a: np.linalg.norm(pose(data, a)[0]*1000-survey.anchor))
    for arm in arms:
        for actions in _poses(data, arm, survey, view_yaw_deg=getattr(req, 'view_yaw_deg', None) or 0.,
                              view_yaws_deg=getattr(req, 'view_yaws_deg', None)):
            if cancel.is_set():
                raise InterruptedError
            stages, _, error = _prepare(context, data, arm, actions, cancel, protect=True)
            if stages:
                for step, name in zip(stages, ('inspect', 'inspect', 'scan_return')):
                    step.name = name
                return stages
    raise VisionError('观察路径预检失败：'+error.message, error.code)


def check_scene(before, latest, survey, destination):
    # An approach can cross a surface outside the click patch, including
    # one only seen by the head. Validate both full frames before motion.
    if len(before) >= 6:
        frame_guard.validate_program(latest)
    if frame_guard.changed(before[:5], latest[:5] if latest else None, survey.uv, destination):
        raise VisionError('观察期间目标或落点变化，不使用旧点云', 'STALE_FRAME')
    # A surface hidden in the head image may be visible only from the side.
    # Compare after returning to the starting pose, not during the wrist sweep.
    a, camera = before[1]
    b, other = latest[1]
    if a.shape != b.shape or any(not np.allclose(camera[k], other[k], atol=1e-6, rtol=0)
                                 for k in ('K', 'T_world_cam')):
        raise VisionError('侧面相机标定变化', 'STALE_FRAME')
    change = frame_guard.depth_changes(a, b)
    if change.any() and uniform_filter(change.astype(np.float32), size=5).max() >= .8:
        raise VisionError('侧面深度发生变化，丢弃局部点云', 'STALE_FRAME')


def _round_trip(robot, live, req, survey, views, refresh, capture, cancel, result):
    stages = plan_inspection(robot, req, survey, cancel, views)
    arm = stages[0].arm
    report = result.inspection
    report.update(arm=arm, views=[], motion_s=round(sum(s.command.report.duration_s for s in stages), 3))
    if 'view_yaws_deg' in report:
        report['focus_mm'] = _focus(survey).round(3).tolist()
    samples = []

    def expose(name):
        if cancel.is_set():
            raise InterruptedError
        depth, params = perception.calibrated_depth(capture(name), mask='arm_depth_m')
        origin = np.asarray(params['T_world_cam'])[:3, 3]*1000
        report['views'].append(dict(camera=name, origin_mm=origin.round(2).tolist(),
                                    range_mm=round(float(np.linalg.norm(survey.anchor-origin)), 2)))
        samples.append((depth, params))

    for name in ('head_overview', 'table_side'):
        expose(name)
    u, v = survey.uv
    depth, params = samples[0]
    if not np.isfinite(depth[v, u]) or depth[v, u] <= 0:
        raise VisionError('近拍前锚点深度失效', 'SENSOR_ERROR')
    if abs(depth[v, u]-params['arm_depth_m'][v, u]) <= .0005:
        raise VisionError('目标被机械臂遮挡', 'SEGMENTATION_FAILED')
    check_scene(views, refresh(), survey, getattr(req, 'destination_uv', None))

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
    check_scene(views, refresh(), survey, getattr(req, 'destination_uv', None))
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
    live = robot.motion_token()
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


def inspect(robot, live, req, survey, views, refresh, capture, cancel, result, *, allow_patch=False):
    from .local_fusion import fuse
    samples = _round_trip(robot, live, req, survey, views, refresh, capture, cancel, result)
    if samples is None:
        return None
    report = result.inspection
    fused = fuse(samples, survey.anchor, survey.segment, allow_patch=allow_patch)
    report.update(voxel_mm=fused.voxel_mm, local_voxels=len(fused.points))
    if fused.confirmed_rays_mm is not None:
        report['confirmed_rays_mm'] = fused.confirmed_rays_mm.round(3).tolist()
    if fused.patch is None:
        report['target_voxels'] = len(fused.segment.points)
    else:
        report['patch_voxels'] = len(fused.patch)
    for view, count, votes in zip(report['views'], fused.view_counts, fused.target_counts):
        view['points'] = int(count)
        view['target_points' if fused.patch is None else 'patch_points'] = int(votes)
    if not any(n >= 20 for n in fused.target_counts[2:]):
        raise VisionError('腕部视角缺少有效目标证据', 'SEGMENTATION_FAILED')
    return fused
