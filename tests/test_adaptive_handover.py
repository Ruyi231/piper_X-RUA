"""Agent-authored poses for the reported exchange, on disposable test fixtures only."""
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program, perception
from tests.rua_trials import OfflineRobot
from tests.test_compare_programs import move
from tests.test_serial_program import grip


def handle_to_body():
    left, right = 'left', 'right'
    first, tilted, upright = [0, 40, 5], [0, 40, 57], [0, 0, 52]
    return [move(right, [10, -215, 156], [0, 0, 0], .19), grip(left, 'set', opening_mm=29),
            move(left, [-7.33403773, 73.95772, 89.21937768], first), move(left, [-56, 69.7, 31], first, .075),
            grip(left, 'close'), move(left, [-56, 69.7, 149], first, .09),
            move(left, [8.46376175, 23.50613586, 131], tilted, .1), grip(right, 'set', opening_mm=81),
            move(right, [-18, -18, 201], upright, .16), move(right, [-18, -18, 126], upright, .075),
            grip(right, 'close', receive_from=left), grip(left, 'open'),
            move(left, [45.22292021, 80.11027608, 211.43466653], tilted, .105),
            move(right, [-4, -200, 145], [0, 0, 42], .105), move(right, [-4, -200, 41], [0, 0, 42], .075),
            grip(right, 'open'), move(right, [-4, -200, 145], [0, 0, 42], .12)]


def test_airborne_mug_without_width_then_misestimated_width():
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, frame = robot.capture_observation(('head_overview', 'table_side'))
        fid = frame['frame_id']
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        actions = handle_to_body()
        # Compare a guessed 77 mm and omitted width. The old implicit 65 mm
        # travel limit would reject the actual ~62 mm hold before contact.
        guessed = handle_to_body()
        guessed[10]['expected_width_mm'] = 77
        req = CompareProgramsRequest(frame_id=fid, preflight='physics',
                                     programs=[dict(actions=a) for a in (actions, guessed)])
        initial = robot.data
        batch = motion_program.run(robot, req, Event(), views, preview=True, refresh=lambda: views)
        assert batch.ok and all(row['ok'] for row in batch.evaluations), batch
        unhinted, hinted = [row['contacts'][1] for row in batch.evaluations]
        assert 'expected_mm' not in unhinted and hinted['expected_mm'] == 77
        assert unhinted['jaw_mm'] == hinted['jaw_mm'] < 65
        np.testing.assert_array_equal(initial.ctrl, robot.data.ctrl)
        np.testing.assert_array_equal(initial.qpos, robot.data.qpos)
        request = ProgramRequest(frame_id=fid, actions=actions)
        result = motion_program.run(robot, request, Event(), views, preview=False, refresh=lambda: views)
        assert result.ok and len(result.steps) == 17 and result.grasp['width_source'] == 'rgbd', result
        receive = result.steps[10]
        print('adaptive handover', result.steps[4]['jaw_mm'], receive)
        assert receive['same_load'] and result.steps[11]['stage'] == 'open'
        assert 'release_check' not in result.steps[11] and result.steps[15]['release_check']['ok']
        assert receive['contact']['alignment'] and receive['contact']['stable_ms'] >= 20
        assert min(receive['contact']['pad_normal_n']) > .25 and receive['contact']['shank_normal_n'] == 0
        assert receive['contact']['peak_penetration_mm'] < 1.
        mj.mj_step(robot.model, robot._live, nstep=500)
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
    finally:
        robot.close()


def test_optional_width_never_bypasses_missing_returns_or_shank_clearance():
    def evaluate(points):
        return perception.evaluate_grasp([(None, {})], np.zeros(3), Rotation.identity(), 65.,
                                         cloud=(np.array(points, float), 0))
    with pytest.raises(perception.VisionError) as error:
        evaluate([[0, 0, 0]]*5)
    assert error.value.code == 'NO_GRASP'
    pads = [[x, y, 0] for x in range(-6, 7) for y in (-15, 15)]
    assert evaluate(pads)['width_mm'] == 30
    with pytest.raises(perception.ClearanceError) as error:
        evaluate(pads+[[0, 19, 24], [0, 19, 25]])
    assert error.value.detail['part'] == 'shank'
