"""Task programs on disposable robots. Only the fixture selects pixels/poses."""
from threading import Event

import json

import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim.motion_program import run
from tests.rua_trials import OfflineRobot


def program(scene):
    # Physical test fixture only; no layout lookup in skill/agent code.
    if scene == 'push_target':
        contacts = [('right', [-65,-75,24], [-65,-135,21], [-65,35,21])]
    elif scene == 'rail_slider':
        contacts = [('left', [25,70,48], [80,70,42], [-69,70,42])]
    else:
        contacts = [(arm, [-45,y,48], [-45,y,75], [-45,y,47]) for arm,y in [('right',-83), ('left',83)]]
    commands = []
    for arm, surface, start, target in contacts:
        commands.extend([dict(arm=arm, type='gripper', action='set', opening_mm=0),
                         dict(arm=arm, type='move_arc', target_xyz_mm=start, target_rpy_deg=[0,0,0], clearance_mm=22),
                         dict(arm=arm, type='press' if scene == 'button_sequence' else 'push', surface_xyz_mm=surface,
                              target_xyz_mm=target, max_speed_mps=.04)])
    return commands


@pytest.mark.parametrize('scene', ['push_target','rail_slider','button_sequence'])
def test_contact_tasks(scene):
    robot = OfflineRobot()
    try:
        robot.reset(scene)
        for _ in range(100):
            robot._tick()
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True)
        req = ProgramRequest(frame_id=fid, actions=program(scene), finish='home')
        initial = robot.data
        pre = run(robot, req, Event(), views, preview=True, refresh=lambda: views)
        print('preview', scene, pre.code, pre.failed_index, pre.message, pre.collision)
        assert pre.ok and not pre.steps
        np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
        out = run(robot, req, Event(), views, preview=False, refresh=lambda: views)
        print(scene, out.code, out.message, robot.state().task_progress)
        assert out.ok and robot.state().task_success
        assert not robot.state().in_box and robot.state().task_progress == 1.
        contacts = [s['contact'] for s in out.steps if s['stage'] in ('push','press')]
        assert len(contacts) == (2 if scene == 'button_sequence' else 1)
        assert all(t['samples'] > 1 and t['released'] for t in contacts)
        for arm in ('left', 'right'):
            np.testing.assert_allclose(getattr(robot.state(), arm).xyz_mm, frame[arm]['xyz_mm'], atol=1.)
        robot.reset(scene)
        assert robot.state().task_progress == 0 and not robot.state().task_success
    finally:
        robot.close()


def test_contact_preflight_keeps_guards_and_no_missing_surface():
    commands = program('push_target')
    with pytest.raises(ValidationError):
        ProgramRequest(frame_id='x', actions=[dict(commands[-1], max_speed_mps=.2)])
    robot = OfflineRobot()
    try:
        robot.reset('push_target')
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True)
        initial = robot.data
        bad = [dict(commands[-1], surface_xyz_mm=[0, 0, 180]),
               dict(commands[-1], target_xyz_mm=[-65, 85, 21]),
               dict(type='move_linear', arm='right', target_xyz_mm=[-65, 35, 21])]
        req = CompareProgramsRequest(frame_id=fid, programs=[dict(actions=commands[:2]+[a]) for a in bad])
        result = run(robot, req, Event(), views, preview=True, refresh=lambda: views)
        assert [e['code'] for e in result.evaluations] == [
            'INSUFFICIENT_POINTS', 'INVALID_REQUEST', 'OBSTACLE_COLLISION']
        np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
        robot.reset('single_pick_place')
        _, frame = robot.capture_observation()
        views = robot.skill_views(frame['frame_id'], program=True)
        req = ProgramRequest(frame_id=frame['frame_id'], actions=commands[-1:])
        assert run(robot, req, Event(), views, preview=False, refresh=lambda: views).code == 'UNSUPPORTED'
    finally:
        robot.close()


def test_guarded_contact_by_image_through_cli(tmp_path):
    from PIL import Image
    from tests.live import service
    from tests.test_skills import cli, centroid
    with service(tmp_path/'episodes') as (http, _):
        assert cli(http, 'scenes')['button_sequence']['kind'] == 'press'
        cli(http, 'reset', '--scene', 'button_sequence')
        photo = cli(http, 'look')
        with Image.open(photo['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        actions = []
        for arm, mask in [('right', (b-r > 170) & (b-g > 100)), ('left', (r-b > 180) & (r-g > 95))]:
            u, v = centroid(mask)
            point = cli(http, 'pixel2world', '--cam', 'head_overview', '--u', u, '--v', v,
                        '--frame-id', photo['frame_id'])
            xyz = np.asarray(point['xyz_mm'])
            actions += [dict(type='gripper', action='set', opening_mm=0, arm=arm),
                        dict(type='move_arc', arm=arm, target_xyz_mm=(xyz+[0,0,27]).tolist()),
                        dict(type='move_guarded', arm=arm, surface_xyz_mm=xyz.tolist(),
                             target_xyz_mm=(xyz-[0,0,1]).tolist(), retract_mm=27, force_limit_n=10, contact_radius_mm=47)]
        result = cli(http, 'execute-program', '--frame-id', photo['frame_id'], '--actions', json.dumps(actions))
        assert result['ok'] and [s['stage'] for s in result['steps'][-2:]] == ['return_home']*2
        assert 'task_progress' not in cli(http, 'state')
        assert http.get('/api/state').json()['task_success']
