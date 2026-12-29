"""Physical acceptance of furnished tasks, including negative and disturbance cases."""
import mujoco as mj
import numpy as np
import pytest

from shared.objects import WORK_ITEMS
from shared.schemas import CAMERAS
from sim.objectives import GOALS
from tests.rua_trials import OfflineRobot
from tests.test_segmented_program import photo, segment
from tests.worksite_trials import ROUTES, pose, transfer


@pytest.fixture(scope='module')
def bench():
    robot = OfflineRobot()
    yield robot
    robot.close()


def settle(robot, ticks=250):
    for _ in range(ticks):
        robot._tick()
    assert not robot.data.warning.number.any()
    assert robot._contact_error(robot.data) is None


@pytest.mark.parametrize('scene', WORK_ITEMS)
def test_furnished_assembly_and_reset(bench, scene):
    assert set(WORK_ITEMS) == set(GOALS) == set(ROUTES)
    assert bench.reset(scene).ok
    model = bench.model
    assert model.nu == 16 and model.neq == 2 and model.ncam == 4
    start = bench.data
    assert start.ncon == 0
    settle(bench, 500)
    before = bench.state()
    assert not before.task_progress and not before.task_success and not any(before.task_checks.values())
    assert before.object_mm is None and not before.in_box
    assert {obj.id for obj in before.objects} == WORK_ITEMS[scene].keys()
    for i in bench._payloads:
        joint = model.body_jntadr[i]
        assert model.jnt_type[joint] == mj.mjtJoint.mjJNT_FREE
        assert .03 < model.body_mass[i] < .25
        np.testing.assert_allclose(bench.data.xpos[i], start.xpos[i], atol=.004)
        parts = np.flatnonzero(model.geom_bodyid == i)
        for arm in ('left', 'right'):
            assert bench._allowed[model.geom(arm+'_pad1').id, parts].all()
            assert not bench._allowed[model.geom(arm+'_shank1').id, parts].any()
    assert np.linalg.norm(bench.data.qvel) < .01
    images, _ = bench.capture_observation()
    assert set(images) == set(CAMERAS)
    for rgb, _ in images.values():
        assert rgb.shape == (480, 640, 3) and rgb.std() > 10

    for index, actions in enumerate(ROUTES[scene], 1):
        # The same geometry preflight, force gate, actual PD tracking and
        # post-release depth recheck as the live program endpoint.
        result = segment(bench, photo(bench), actions, finish='home')
        assert result.ok, result
        assert all(row['status'] == 'home_verified' for row in result.arm_finish.values())
        assert result.steps[3]['contact']['bilateral'] and result.steps[7]['release_check']['ok']
        settle(bench)
        state = bench.state()
        assert sum(state.task_checks.values()) == index, state.task_checks
        assert state.task_progress == index/len(ROUTES[scene])
        assert state.task_success == (index == len(ROUTES[scene]))

    assert bench.reset(scene).ok
    assert not bench.state().task_progress and not any(bench.state().task_checks.values())


def test_rack_is_an_obstacle_and_a_dislodged_lid_loses_credit(bench):
    bench.reset('kitchen_breakfast')
    settle(bench)
    initial = bench.data
    blocked = segment(bench, photo(bench), [pose('left', -79, 0, 150), pose('left', -79, 0, 45)])
    assert not blocked.steps and blocked.code == 'OBSTACLE_COLLISION', blocked
    np.testing.assert_array_equal(initial.ctrl, bench.data.ctrl)
    bench.reset('kitchen_canister')
    settle(bench)
    # This time put the lid on FIRST, so the plate is still empty. A frame
    # near the target height or over the wrong support cannot complete it.
    lid = transfer('right', (-50, -175, 29), (-45, 170, 95), 50)
    # The right wrist would hit the idle left gripper in this alternate order.
    lid.insert(0, pose('left', 0, 347, 185))
    placed = segment(bench, photo(bench), lid, finish='home')
    assert placed.ok, placed
    settle(bench)
    assert bench.state().task_checks == {'茶罐归位': False, '罐盖对中': True}
    bench._live.body('tea_lid').xfrc_applied[0] = 1.5
    for _ in range(50):
        bench._tick()
    assert not any(bench.state().task_checks.values())
