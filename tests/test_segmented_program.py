"""Independent, agent-chosen segment boundaries. No fixed task graph."""
import json
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from pydantic import ValidationError

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program
from tests.rua_trials import OfflineRobot
from tests.test_adaptive_handover import handle_to_body
from tests.test_serial_program import grip, line


def photo(robot):
    _, frame = robot.capture_observation(('head_overview', 'table_side'))
    return frame


def segment(robot, frame, actions, *, compare=False, finish='hold'):
    fid = frame['frame_id']
    plan = ProgramRequest(frame_id=fid, actions=actions, finish=finish)
    if compare:
        req = CompareProgramsRequest(frame_id=fid, programs=[dict(actions=actions, finish=finish)])
    else:
        req = plan
    # Match Controller._skill: comparison uses one mask per candidate arm.
    masks = dict(moving_arms=(plan.pickup_arm,) if plan.pickup_arm else ()) if compare else dict(moving_arm=plan.pickup_arm)
    views = robot.skill_views(fid, program=True, **masks)
    return motion_program.run(robot, req, Event(), views, preview=compare,
                              refresh=lambda: robot.verification_views(fid, views))


@pytest.mark.parametrize('donor,receiver', [('left', 'right'), ('right', 'left')])
def test_standalone_receive_needs_a_real_donor(donor, receiver):
    robot = OfflineRobot()
    try:
        frame = photo(robot)
        start = robot.data
        for action in (grip(receiver, 'close', receive_from=donor), grip(donor, 'open', release_to=receiver)):
            result = segment(robot, frame, [action])
            assert result.code == 'GRASP_FAILED' and not result.steps and result.failed_index == 0
        np.testing.assert_array_equal(start.ctrl, robot.data.ctrl)
        for actions in ([grip(donor, 'open', release_to=donor)], [grip(donor, 'set', opening_mm=80, release_to=receiver)],
                        [grip(donor, 'close'), grip(donor, 'open'), grip(receiver, 'close')]):
            with pytest.raises(ValidationError):
                ProgramRequest(frame_id='f', actions=actions)
    finally:
        robot.close()


def test_multiframe_transfer_does_not_require_a_new_pickup_or_a_future_route():
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        actions = handle_to_body()
        initial = photo(robot)
        picked = segment(robot, initial, actions[:5])
        assert picked.ok and picked.grip_state == dict(left='holding', right='empty', same_load=False), picked
        assert segment(robot, initial, actions[7:11]).code == 'STALE_FRAME'
        # Decide the carry only *after* observing the pickup. The fingers
        # now occlude and split the originally connected grasp surface.
        transport = segment(robot, photo(robot), [dict(type='assert_grasp', arm='left'), *actions[5:7]])
        assert transport.ok and transport.grip_state == picked.grip_state, transport
        # Simulate a pause to observe the measured result, not a request-time rollout.
        for _ in range(250):
            robot._tick()
        fresh = photo(robot)
        assert fresh['grip_state'] == picked.grip_state
        start = robot.data
        carry = robot._carry
        implicit = segment(robot, fresh, [grip('right', 'close')])
        assert implicit.code == 'GRASP_FAILED' and not implicit.steps
        rejected = segment(robot, fresh, actions[7:9]+[line('right', -900, 100)])
        assert rejected.code == 'WORKSPACE_LIMIT' and not rejected.steps and rejected.failed_index == 2, rejected
        report = segment(robot, fresh, actions[7:11], compare=True)
        row, = report.evaluations
        assert row['ok'] and row['runtime_checks'] == ['transfer'], row
        assert robot._carry is carry
        np.testing.assert_array_equal(start.ctrl, robot.data.ctrl)
        np.testing.assert_array_equal(start.qpos, robot.data.qpos)
        received = segment(robot, fresh, actions[7:11])
        assert received.ok and received.grip_state['same_load'] and received.steps[-1]['same_load'], received
        assert json.loads(received.model_dump_json())['grip_state']['same_load'] is True
        assert 'holder_view' not in robot.planning_views()[0][1]  # no single holder
        both = photo(robot)
        assert json.loads(json.dumps(both))['grip_state']['same_load'] is True
        blocked = segment(robot, both, actions[12:13])
        assert blocked.code == 'BUSY' and not blocked.steps
        # Standalone trajectory checks must not use the payload pad
        # exemption to authorize dragging while both grippers are loaded.
        direct = robot.check_reachability('left', [dict(xyz_mm=actions[12]['target_xyz_mm'])])
        assert direct.code == 'BUSY'
        released = segment(robot, both, [dict(actions[11], release_to='right')])
        assert released.ok and released.grip_state == dict(left='empty', right='holding', same_load=False), released
        assert robot._carry.payload.arm == 'right'
        placed = segment(robot, photo(robot), [dict(type='assert_grasp', arm='right'), *actions[12:]], finish='home')
        assert placed.ok and placed.grip_state == dict(left='empty', right='empty', same_load=False), placed
        assert all(placed.arm_finish[a]['status'] == 'home_verified' for a in ('left', 'right'))
        assert robot._carry is None
        mj.mj_step(robot.model, robot._live, nstep=500)
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
    finally:
        robot.close()


def test_live_cli_can_continue_a_held_load_with_different_boundaries(tmp_path):
    from tests.live import service
    from tests.test_serial_program import airborne_cube
    from tests.test_skills import cli

    # Caller explicitly unwinds after release: the new measured start
    # differs from a single long predicted route to Home.
    actions = airborne_cube() + [line('right', -224, 160, [0, 0, 90])]
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'bimanual_handover')
        for start, end in [(0, 5), (5, 11), (11, len(actions))]:
            frame = cli(http, 'look')
            if start:
                assert frame['grip_state'] == result['grip_state']
            finish = 'home' if end == len(actions) else 'hold'
            result = cli(http, 'execute-program', '--brief', '--frame-id', frame['frame_id'],
                         '--finish', finish, '--actions', json.dumps(actions[start:end]))
            assert result['ok'] and result['executed'], result
            if start == 5:
                assert result['transfers'] == [dict(index=4, arm='right', same_load=True)]
                assert result['grip_state'] == dict(left='empty', right='holding', same_load=False)
        assert http.get('/api/state').json()['objects'][0]['released_in_box']
