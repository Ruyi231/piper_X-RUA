"""Physical acceptance of furnished tasks, including negative and disturbance cases."""
import mujoco as mj
import numpy as np
import pytest

from shared.objects import WORK_ITEMS
from shared.schemas import CAMERAS
from sim.objectives import GOALS
from tests.rua_trials import OfflineRobot
from tests.test_analyze_region import analyze
from tests.test_segmented_program import photo, segment
from tests.worksite_trials import INSPECTIONS, ROUTES, pose, transfer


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
        frame = photo(bench)
        if inspection := INSPECTIONS.get((scene, index-1)):
            arm, uv = inspection
            near = analyze(bench, frame['frame_id'], uv, scan='always', arm=arm)
            assert near.ok and near.inspection['baseline_mm'] >= 30, near
            frame['frame_id'] = near.inspection['frame_id']
        result = segment(bench, frame, actions, finish='home')
        assert result.ok, result
        assert all(row['status'] == 'home_verified' for row in result.arm_finish.values())
        if any(a['type'] == 'move_guarded' for a in actions):
            stroke, = [s['contact'] for s in result.steps if s['stage'] == 'move_guarded']
            assert stroke['released'] and 0 < stroke['peak_normal_n'] <= stroke['force_limit_n']
        else:
            close, = [s for s in result.steps if s['stage'] == 'close']
            release, = [s for s in result.steps if s['stage'] == 'open']
            assert close['contact']['bilateral'] and release['release_check']['ok']
            if inspection:
                assert result.grasp['payload']['mode'] == 'tracked'
        settle(bench)
        state = bench.state()
        assert sum(state.task_checks.values()) == index, state.task_checks
        assert state.task_progress == index/len(ROUTES[scene])
        assert state.task_success == (index == len(ROUTES[scene]))

    if scene == 'pantry_drawer':
        # The loaded box must have followed the drawer, not stayed on the
        # table after a momentary contact. An external pull revokes closure.
        assert bench.data.joint('runner').qpos[0] < .005
        assert bench.data.body('biscuit_box').xpos[0] < -.145
        bench._live.body('drawer').xfrc_applied[0] = 1.5
        for _ in range(50):
            bench._tick()
        assert not bench.state().task_success and not bench.state().task_checks['关严']
    elif scene == 'workshop_bridge':
        # Losing either real support or disturbing the beam must revoke credit.
        monitor = bench._station
        goal = GOALS[scene][-1]
        supports = {(model.body('crossbar').id, True, model.body(key).id)
                    for key in ('pier_a', 'pier_b')}
        assert monitor._seated(bench.data, goal, set(), supports)
        for edge in supports:
            assert not monitor._seated(bench.data, goal, set(), supports-{edge})
            assert not monitor._seated(bench.data, goal, {edge[-1]}, supports)
        bench._live.body('crossbar').xfrc_applied[0] = 1.6
        for _ in range(60):
            bench._tick()
        assert not bench.state().task_success and not bench.state().task_checks['两端架稳']

    assert bench.reset(scene).ok
    assert not bench.state().task_progress and not any(bench.state().task_checks.values())


def test_workshop_seats_reject_wrong_axis_and_require_real_bottom_contact(bench):
    # Only test fixtures set poses; let gravity settle each free body on the jig.
    def release(name, x, y, z, angle):
        q = bench._live.joint(name+'_free').qpos
        half = np.deg2rad(angle)/2
        q[:] = [x, y, z, np.cos(half), 0, 0, np.sin(half)]

    bench.reset('workshop_keying')
    release('insert_a', -.161, .112, .045, 135)
    release('insert_b', -.161, -.112, .045, -45)
    settle(bench, 500)
    assert bench.data.body('insert_a').xpos[2] > .037  # rests across the lips
    assert bench.data.body('insert_b').xpos[2] < .023
    assert bench.state().task_checks == {'橙件嵌入': False, '青件嵌入': True}
    bench.reset('workshop_bridge')
    release('pier_a', -.154, .051, .044, 0)
    release('pier_b', -.154, -.051, .044, 0)
    release('crossbar', -.154, 0, .096, 101)
    settle(bench, 500)
    # Both supports in contact and centred but rotated 11° away from the axis.
    assert abs(bench.data.body('crossbar').xpos[2]-.090) < .002
    assert bench.state().task_checks == {'青柱就位': True, '蓝柱就位': True, '两端架稳': False}


def test_shelf_blocks_vertical_entry_for_the_load_not_just_the_gripper(bench):
    bench.reset('pantry_shelf')
    settle(bench)
    arm, uv = INSPECTIONS['pantry_shelf', 1]
    near = analyze(bench, photo(bench)['frame_id'], uv, scan='always', arm=arm)
    assert near.ok
    actions = ROUTES['pantry_shelf'][1]
    blocked = [*actions]
    for i in (4, 5):
        x, y, _ = actions[i]['target_xyz_mm']
        blocked[i] = pose(arm, x, y, 190, -90)
    blocked.insert(6, actions[5])
    before = bench.data
    report = segment(bench, near.inspection, blocked, compare=True, finish='home')
    row, = report.evaluations
    assert row['code'] == 'OBSTACLE_COLLISION' and row['collision']['kind'] == 'payload', row
    np.testing.assert_array_equal(bench.data.ctrl, before.ctrl)


def test_drawer_only_handle_is_a_guarded_target_and_empty_cycle_never_passes(bench):
    bench.reset('pantry_drawer')
    m = bench.model
    assert bench._targets - bench._payloads == {m.body('drawer_pull').id}
    pull = m.geom('drawer_grip').id
    for arm in ('left', 'right'):
        pad = m.geom(arm+'_pad1').id
        assert bench._allowed[pad, pull] and not bench.program_contacts(arm, False)[pad, pull]
        assert not bench._allowed[m.geom(arm+'_shank1').id, pull]
        for part in ('drawer_front', 'drawer_side1', 'drawer_floor', 'cabinet_roof', 'pull_bracket1'):
            assert not bench._allowed[pad, m.geom(part).id]
    for route in ROUTES['pantry_drawer'][::2]:
        settle(bench)
        moved = segment(bench, photo(bench), route, finish='home')
        assert moved.ok, moved
        settle(bench)
        assert bench.state().task_checks == {'曾拉开': True, '饼干入屉': False, '关严': False}
    assert bench.data.joint('runner').qpos[0] < .005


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
