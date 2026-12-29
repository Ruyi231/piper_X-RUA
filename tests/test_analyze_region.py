"""RGB-D only, real offscreen views and PD control on isolated fixtures."""
import json
from concurrent.futures import ThreadPoolExecutor
from threading import Event
from time import perf_counter, sleep

import mujoco as mj
import numpy as np
import pytest

from shared.schemas import AnalyzeRegionRequest, CompareProgramsRequest, RegionRequest
from sim import motion_program
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli
from tests.test_compare_programs import handover


def analyze(robot, fid, uv, *, cancel=None, **fields):
    req = AnalyzeRegionRequest(frame_id=fid, target_uv=uv, **fields)
    views = robot.skill_views(fid, program=True, moving_arm='both')
    return motion_program.run(robot, req, cancel or Event(), views, preview=True,
                              refresh=lambda: robot.skill_views(fid, program=True),
                              scan=robot.inspection_depth if req.scan != 'off' else None)


def test_cup_empty_height_then_authorized_inspection_and_handover_preview(monkeypatch):
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid, uv = meta['frame_id'], (279, 196)
        roi = RegionRequest(frame_id=fid, cam_id='head_overview', roi=[[259, 172], [302, 226]],
                            z_range_mm=[55, 90], stride=1)
        empty = robot.region(roi, include_points=False)
        assert empty['code'] == 'EMPTY_SELECTION' and empty['raw_valid_count'] > 1000, empty
        before = robot.data
        with monkeypatch.context() as guard:
            guard.setattr(robot, '_submit', lambda *_a, **_k: pytest.fail('read-only motion'))
            fixed = analyze(robot, fid, uv)
            assert fixed.ok and not fixed.steps and fixed.inspection['frame_id'] == fid
            assert fixed.inspection['reason'] == 'sparse' and not fixed.inspection['views']
            assert 47 < fixed.geometry['max_mm'][2] < 50
        result = analyze(robot, fid, uv, scan='auto', arm='left')
        assert result.ok, result
        assert not result.grasp and result.selected_arm is None
        assert [s['stage'] for s in result.steps] == ['inspect', 'inspect', 'scan_return']
        assert all(s['arm'] == 'left' for s in result.steps)
        report = result.inspection
        assert [v['camera'] for v in report['views']] == [
            'head_overview', 'table_side', 'left_wrist', 'left_wrist']
        assert report['baseline_mm'] >= 30 and all(v['target_points'] >= 20 for v in report['views'][2:])
        assert not result.geometry['low_evidence'] and 45 < result.geometry['height_mm'] < 51
        assert result.geometry['bands'] and 0 < len(result.geometry['points_mm']) <= 512
        assert robot.data.time > before.time
        new = report['frame_id']
        assert new != fid and robot.skill_views(fid, program=True) is None
        again = analyze(robot, new, uv, scan='always', arm='auto')
        assert again.code == 'STALE_FRAME' and not again.steps
        views = robot.skill_views(new, program=True, moving_arms=('left',))
        assert len(views[0][1]['wrist_points_mm']) > 20
        # Reuse evidence in an agent-specified plan, with no new photo or live grasp.
        batch = CompareProgramsRequest(preflight='physics', frame_id=new, programs=[dict(actions=handover(35))])
        original = robot.data
        verdict = motion_program.run(robot, batch, Event(), views, preview=True,
                                     refresh=lambda: robot.skill_views(new, program=True))
        assert verdict.ok and verdict.evaluations[0]['ok'], verdict
        assert verdict.evaluations[0]['contacts'][1]['same_load']
        np.testing.assert_array_equal(robot.data.qpos, original.qpos)
    finally:
        robot.close()


def test_live_analysis_admission_and_cancellation(tmp_path):
    with service(tmp_path/'episodes') as (http, _), ThreadPoolExecutor(1) as pool:
        fid = cli(http, 'look')['frame_id']
        url = '/api/analyze_region'
        request = dict(frame_id=fid, target_uv=[253, 255])
        for bad in [dict(scan='auto'), dict(scan='always'), dict(scan='on', arm='left'),
                    dict(view_yaw_deg=0, arm='left'), dict(view_yaw_deg=90, scan='always', arm='auto'),
                    *(dict(view_yaw_deg=v, scan='auto', arm='left') for v in (False, '30', -181, 181)),
                    dict(view_yaws_deg=[0, 60], arm='auto', scan='always'),
                    dict(view_yaws_deg=[0, 60], arm='left', view_yaw_deg=30, scan='auto'),
                    dict(view_yaws_deg=[178, -172], arm='right', scan='always'),
                    dict(target_uv=[640, 255]), dict(grasp_part='body')]:
            denied = http.post(url, json=dict(request, **bad))
            assert denied.status_code == 422 and denied.json()['code'] == 'INVALID_REQUEST'
        near = cli(http, 'analyze-region', '--frame-id', fid, '--target', 253, 255,
                   '--scan', 'auto', '--arm', 'auto', '--brief')
        assert near['executed'] is False and near['inspection']['reason'] == 'sufficient'
        assert near['frame_id'] == fid and near['geometry']['bands']
        assert 'grasp_suggestions' not in near['geometry']
        directed = cli(http, 'analyze-region', '--frame-id', fid, '--target', 253, 255, '--brief',
                       '--scan', 'auto', '--arm', 'left', '--view-yaws', 178, -142)
        assert directed['inspection']['view_yaws_deg'] == [178., -142.] and not directed['executed']
        assert directed['frame_id'] == fid
        assert http.post(url, json=dict(request, suggest_grasps='true')).status_code == 422
        suggested = cli(http, 'analyze-region', '--frame-id', fid, '--target', 253, 255,
                        '--suggest-grasps', '--brief')
        assert suggested['frame_id'] == fid and suggested['executed'] is False
        rows = suggested['geometry']['grasp_suggestions']
        assert 1 < len(rows) <= 8 and not suggested.get('grasp')
        assert all(set(r) == {'xyz_mm', 'rpy_deg', 'opening_mm', 'expected_width_mm'} for r in rows)
        checked = cli(http, 'evaluate-grasps', '--frame-id', fid, '--arm', 'left', '--candidates', json.dumps(rows))
        assert not checked['steps'] and any(row['ok'] for row in checked['evaluations'])
        evidence = cli(http, 'diagnostics', near['diagnostics_id'], '--section', 'geometry')['result']
        assert 'points_mm' not in near['geometry'] and 0 < len(evidence['points_mm']) <= 512
        forced = dict(request, scan='always', arm='left', view_yaw_deg=35.)
        job = pool.submit(http.post, url, json=forced, timeout=30)
        deadline = perf_counter()+10
        while perf_counter() < deadline:
            state = http.get('/api/state').json()
            if state['trajectory'] and state['skill']['stage'] == 'inspect':
                break
            sleep(.01)
        assert state['busy'] and state['skill']['stage'] == 'inspect'
        assert http.post(url, json=forced).json()['code'] == 'BUSY'
        http.post('/api/estop', json={'active': True}).raise_for_status()
        failed = job.result(timeout=1).json()
        assert failed['code'] == 'ESTOP_ACTIVE' and not failed['geometry']
        assert failed['steps'] and 'frame_id' not in failed['inspection']
        assert http.post(url, json=forced).json()['code'] == 'ESTOP_ACTIVE'


@pytest.mark.parametrize('arm,yaw', [('right', -180.), ('left', 112.), ('right', -42.25), ('left', 180.)])
def test_requested_azimuth_rotates_both_views_not_the_return_or_focus(arm, yaw):
    from scipy.spatial.transform import Rotation
    from sim.active_perception import Survey, _poses
    from sim.kinematics import measured_fk, robot_model
    data = measured_fk(robot_model()[0].qpos0)
    focus = np.array([15., 27., 44.])
    survey = Survey((0, 0), focus, None, 'requested')
    z = Rotation.from_euler('z', yaw, degrees=True)
    expected = list(_poses(data, arm, survey))
    proposed = list(_poses(data, arm, survey, view_yaw_deg=yaw))
    assert expected and len(proposed) == len(expected)
    for before, after in zip(expected, proposed):
        assert before[-1] == after[-1]
        pair = z.apply(np.array([p.target_xyz_mm for p in before[:2]])-focus)+focus
        actual = np.array([p.target_xyz_mm for p in after[:2]])
        assert np.allclose(actual, pair) or np.allclose(actual[::-1], pair)
        assert np.mean([p.target_rpy_deg[2] for p in after[:2]]) == pytest.approx(yaw)


def test_infeasible_directed_inspection_does_not_switch_arm_or_default_view(monkeypatch):
    from sim import active_perception as active
    from sim.safety import reject
    robot = OfflineRobot()
    tried = []

    def blocked(ctx, data, arm, actions, *args, **kwargs):
        tried.append((arm, np.mean([a.target_rpy_deg[2] for a in actions[:2]])))
        return [], None, reject('test obstacle', 'OBSTACLE_COLLISION')

    try:
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, frame = robot.capture_observation(('head_overview', 'table_side'))
        monkeypatch.setattr(active, '_prepare', blocked)
        monkeypatch.setattr(robot, '_submit', lambda *args, **opts: pytest.fail('motion dispatched'))
        result = analyze(robot, frame['frame_id'], (253, 255), scan='always', arm='left', view_yaw_deg=52.)
        assert not result.steps and result.code == 'OBSTACLE_COLLISION'
        assert tried and set(tried) == {('left', 52.)}
    finally:
        robot.close()


def test_active_analysis_refuses_payload_and_drops_interrupted_evidence(monkeypatch):
    robot = OfflineRobot()
    try:
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid, uv = meta['frame_id'], (253, 255)
        with monkeypatch.context() as guard:
            from shared.feedback import JawReading
            guard.setattr(robot, 'read_jaw', lambda a: JawReading(40., a == 'right'))
            blocked = analyze(robot, fid, uv, arm='left', scan='always')
            assert blocked.code == 'BUSY' and not blocked.steps
        capture = robot.inspection_depth

        def fail_wrist(camera):
            if camera.endswith('_wrist'):
                raise TimeoutError
            return capture(camera)

        monkeypatch.setattr(robot, 'inspection_depth', fail_wrist)
        failed = analyze(robot, fid, uv, arm='left', scan='always')
        assert failed.code == 'SENSOR_ERROR' and failed.geometry is None
        assert [s['stage'] for s in failed.steps] == ['inspect']
        assert robot.skill_views(fid, program=True) is None
    finally:
        robot.close()


def test_ambiguous_segmentation_preserves_patch_not_grasp(monkeypatch):
    from dataclasses import replace
    from sim import perception
    robot = OfflineRobot()
    try:
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        segment = perception.segment

        def ambiguous(*args, **kwargs):
            # Simulate conflicting instance labels, NOT incompatible measured depths.
            original = segment(*args, **kwargs)
            return replace(original, obstacles=np.vstack([original.obstacles, original.points]))

        monkeypatch.setattr(perception, 'segment', ambiguous)
        result = analyze(robot, fid, (253, 255), arm='left', scan='always', suggest_grasps=True)
        assert result.ok and result.grasp is None, result
        assert result.geometry['grasp_suggestions'] == []
        assert result.geometry['scope'] == 'visible_patch' and result.geometry['low_evidence']
        assert not result.geometry['instance_confirmed'] and not result.geometry['bands']
        assert all(v['patch_points'] >= 20 for v in result.inspection['views'][2:])
        assert [s['stage'] for s in result.steps] == ['inspect', 'inspect', 'scan_return']
        new = result.inspection['frame_id']
        assert new != fid and robot.skill_views(fid, program=True) is None
        assert 'wrist_points_mm' in robot.skill_views(new, program=True)[0][1]
    finally:
        robot.close()
