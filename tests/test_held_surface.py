"""A verified jaw reading and a registered RGB-D load are separate evidence."""
from dataclasses import replace
from threading import Event

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared.feedback import Hold, JawReading
from shared.schemas import GripperRequest, ProgramRequest
from sim import motion_program
from sim.kinematics import ObservedWorld
from sim.payload import Carry
from tests.rua_trials import OfflineRobot
from tests.test_payload import frames
from tests.test_segmented_program import photo, segment
from tests.test_serial_program import grip, line


def test_disconnected_specks_are_not_one_rival_or_exempt_from_collision():
    data = frames()
    x, y = np.mgrid[-32:33, -16:17]
    sheet = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 60.)))
    # Four separate four-pixel fragments, >4 mm from the sheet.
    specks = np.array([[cx+i+.5, cy+j+.5, 63.99] for cx in (-21, 21)
                       for cy in (-9, 9) for i in range(2) for j in range(2)])
    world = ObservedWorld(np.vstack((sheet, specks)))
    moving = world.pickup(data, 'left', 32.)
    assert moving.payload.tree.n == len(sheet)
    np.testing.assert_allclose(moving.points*1000, specks)
    hit = moving.payload.check_environment(moving, np.array([0., 0., .064]), np.eye(3))
    assert hit.code == 'OBSTACLE_COLLISION'
    rival = np.array([[20.5+i, 5.5+j, 63.99] for i in range(4) for j in range(3)])
    ambiguous = ObservedWorld(np.vstack((sheet, rival)))
    assert ambiguous.pickup(data, 'left', 32.) is ambiguous


def test_revealed_surface_requires_calibrated_occlusion_and_one_dense_core():
    data = frames()
    x, y = np.mgrid[-24:25, -16:17]
    top = np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 64.)))
    y, z = np.mgrid[-5:6, 40:64]
    side = np.column_stack((np.full(y.size, -24.), y.ravel(), z.ravel()))
    original = np.vstack((top, side))
    revealed = side + [42., 0., 0.]
    fresh = ObservedWorld(np.vstack((original, revealed)))
    eyes = np.array([[0., 0., .6], [0., 1., .4]])
    load = ObservedWorld(original, eyes=eyes).pickup(data, 'left', 32.).payload
    assert fresh.resume(data, load).payload.anchor == len(original)
    # Rotation and translation into the receiver frame preserve the same rays.
    assert fresh.resume(data, load.rebind(data, 'right')).payload.arm == 'right'
    for missing in (None, np.array([[1., 0., .06], [0., 1., .06]])):
        unsupported = ObservedWorld(original, eyes=missing).pickup(data, 'left', 32.).payload
        assert fresh.resume(data, unsupported) is fresh
    # A second dense surface across a 3.6 mm gap must not be merged into the load.
    separated = revealed[revealed[:, 2] <= 60] + [0., 0., .4]
    ambiguous = ObservedWorld(np.vstack((original, separated)))
    assert ambiguous.resume(data, load) is ambiguous


def table_views():
    # Synchronized, valid depth showing only the table, not a missing sensor.
    depth = np.full((8, 8), .6)
    rgb = np.zeros((8, 8, 3), np.uint8)
    fixed = []
    for x in (-.12, .12):
        pose = np.diag([1., -1., -1., 1.])
        pose[:3, 3] = [x, 0., .6]
        fixed.append((depth, dict(K=[[8., 0., 4.], [0., 8., 4.], [0., 0., 1.]],
                                  T_world_cam=pose, robot_depth_m=np.zeros_like(depth))))
    return [*fixed, fixed[0], (rgb, {}), (rgb, {}), fixed[1]]


def test_a_grazing_edge_needs_adjacent_registered_pixels_and_a_continuous_gradient():
    depth = np.full((18, 16), .5)
    params = dict(T_world_cam=np.eye(4), K=np.diag([500., 500., 1.]))
    scene = ObservedWorld(np.empty((0, 3)))
    scene._views = [(depth, params)]
    def strip(u, z):
        depth[4:14, u] = z
        return np.array([[u/500, v/500, 1.] for v in range(4, 14)])*z
    edge = strip(4, .500)
    first = strip(5, .495)
    assert not scene.adjacent_silhouette(edge, first)
    # Depth step to an independent flat surface: not a continuation.
    assert not scene.adjacent_silhouette(edge, np.vstack((first, strip(6, .495))))
    body = np.vstack((first, strip(6, .492)))
    assert scene.adjacent_silhouette(edge, body)
    assert not scene.adjacent_silhouette(edge+[.0002, 0., 0.], body)
    depth[7, 4] = .45
    assert not scene.adjacent_silhouette(edge, body)


def test_direct_approach_is_only_a_single_use_reference_and_needs_new_depth():
    robot = OfflineRobot()
    try:
        for _ in range(300):
            robot._tick()
        arm = 'left'
        steps = [dict(xyz_mm=[-.49, 99.398, z]) for z in (80, 20)]
        assert robot.check_reachability(arm, steps).reachable and robot._approach is None
        assert robot.move_trajectory(arm, steps).ok
        assert robot._approach.arm == arm and not robot._approach.local._views
        assert robot.sample_joints().carry is None
        assert robot.gripper(GripperRequest(arm=arm, action='close'), Event()).ok
        assert robot._approach is None
        reference = robot.sample_joints().carry
        assert reference.payload is not None and reference.holds[0].reference_mm == pytest.approx(40, abs=1)
        initial = robot.data
        # Even with a good anchor and force readings, the next view must agree.
        result = robot.move_arc(arm, [0, 99, 98], views=table_views())
        assert result.code == 'PAYLOAD_UNVERIFIED', result
        np.testing.assert_array_equal(robot.data.ctrl, initial.ctrl)
        assert robot.sample_joints().carry is reference
        assert robot.move_arc(arm, [0, 99, 98]).ok
        assert robot.sample_joints().carry.payload.anchor > 0
        assert robot.move_trajectory('right', [dict(xyz_mm=[-90, -250, 150])]).ok
        assert robot.sample_joints().carry.holds == reference.holds
        assert robot.move_arc(arm, [0, 40, 120], clearance_mm=10).ok
        assert robot.gripper(GripperRequest(arm=arm, action='open'), Event()).ok
        assert robot.sample_joints().carry is None and robot._approach is None
        assert robot.move_arc(arm, [0, 99, 145], clearance_mm=5).ok and robot._approach
        assert robot.reset('single_pick_place').ok and robot._approach is None
    finally:
        robot.close()


def test_projected_arm_alone_cannot_explain_a_gap_or_contradict_the_other_view():
    views = table_views()
    point = np.array([[0., 0., .1]])
    depth, camera = views[0]
    camera['robot_depth_m'][:] = .38
    camera['robot_depth_m'][0, 0] = 0.  # keep one valid non-robot pixel
    views[0] = np.full_like(depth, .38), camera
    # The second camera sees the table behind the predicted anchor.
    assert not ObservedWorld.from_views(views).robot_occlusion(point).any()
    views[1] = np.full_like(depth, .46), views[1][1]
    assert ObservedWorld.from_views(views).robot_occlusion(point).all()
    camera['robot_depth_m'][:] = .39
    assert not ObservedWorld.from_views(views).robot_occlusion(point).any()


@pytest.mark.parametrize('arm,other', [('left', 'right'), ('right', 'left')])
def test_unknown_surface_blocks_carry_receive_and_direct_paths_not_grip_check(monkeypatch, arm, other):
    robot = OfflineRobot()
    try:
        sample = replace(robot.sample_joints(), carry=Carry((Hold(arm, 32.),), None))
        jaws = {arm: JawReading(32., True, (4., 4.)), other: JawReading(100., False)}
        monkeypatch.setattr(robot, 'sample_joints', lambda: sample)
        monkeypatch.setattr(robot, 'read_jaw', jaws.__getitem__)
        monkeypatch.setattr(robot, '_submit', lambda *a, **kw: pytest.fail('dispatched motion'))
        views = table_views()
        cancel = Event()
        check = dict(type='assert_grasp', arm=arm)

        def preview(*actions):
            req = ProgramRequest(frame_id='f', actions=actions)
            return motion_program.run(robot, req, cancel, views, preview=True, refresh=lambda: views)

        assert preview(check).ok
        carry = line(arm, 50, 140)
        for action in (carry, grip(other, 'close', receive_from=arm)):
            result = preview(check, action)
            assert result.code == 'PAYLOAD_UNVERIFIED' and result.failed_index == 1
            assert result.obstruction == dict(part='payload', arm=arm, holding=True, reason='no_anchor')
            assert not result.steps and result.failure_phase == 'preflight'
        path = [dict(xyz_mm=[0, 50, 140])]
        for entry in (robot.check_reachability, robot.move_trajectory):
            assert entry(arm, path, views=views).code == 'PAYLOAD_UNVERIFIED'
        cancel.set()
        assert preview(carry).code == 'ESTOP_ACTIVE'
        assert robot.move_trajectory(arm, path, views=views, cancel=cancel).code == 'ESTOP_ACTIVE'
        cancel.clear()
        for lost in (JawReading(32., False), JawReading(52., True), JawReading(32., True, (0., 3.))):
            jaws[arm] = lost
            assert preview(check, carry).code == 'GRASP_LOST'
    finally:
        robot.close()


@pytest.mark.parametrize('holder,partner', [('left', 'right'), ('right', 'left')])
@pytest.mark.parametrize('anchor', [False, True])
def test_joint_hold_cannot_drop_an_unmatched_reference_during_release(monkeypatch, holder, partner, anchor):
    """An explicit release_to is not proof that the new frame matches the load."""
    from sim.kinematics import measured_fk
    from sim.payload import Payload
    from tests.test_payload import surface

    robot = OfflineRobot()
    try:
        sample = robot.sample_joints()
        actual = measured_fk(sample.positions)
        marks = surface()*.001+actual.site(holder+'_tcp').xpos-[0., 0., .06]
        payload = Payload.bind(actual, holder, marks) if anchor else None
        holds = (Hold(holder, 32.), Hold(partner, 35.))
        sensor = replace(sample, carry=Carry(holds, payload))
        jaws = {h.arm: JawReading(h.reference_mm, True, (5., 5.)) for h in holds}
        monkeypatch.setattr(robot, 'sample_joints', lambda: sensor)
        monkeypatch.setattr(robot, 'read_jaw', jaws.__getitem__)
        monkeypatch.setattr(robot, 'confirm_transfer', lambda *a: True)
        monkeypatch.setattr(robot, '_submit', lambda *a, **k: pytest.fail('dispatched motion'))
        views = table_views()

        def preview(*actions):
            req = ProgramRequest(frame_id='blind', actions=actions)
            return motion_program.run(robot, req, Event(), views, preview=True, refresh=lambda: views)

        confirm = dict(type='assert_grasp', arm=partner)
        assert preview(confirm).ok
        for arm, other in ((holder, partner), (partner, holder)):
            for release in (grip(arm, 'open'), grip(arm, 'open', release_to=other)):
                row = preview(confirm, release)
                assert row.code == 'PAYLOAD_UNVERIFIED' and row.failed_index == 1, row
                assert row.obstruction == dict(part='payload', arm=arm, holding=True,
                                               reason='unmatched' if anchor else 'no_anchor')
                assert row.failure_phase == 'preflight' and not row.steps
        assert robot.sample_joints().carry.payload is payload
        # Releasing the final load in place is still a distinct operation.
        jaws[partner] = JawReading(100., False)
        sensor = replace(sample, carry=Carry((holds[0],), payload))
        assert preview(grip(holder, 'open')).ok
    finally:
        robot.close()


@pytest.mark.parametrize('pause_above_destination', [False, True])
def test_inverted_handle_two_camera_pick_reobserve_and_check_original_exit(pause_above_destination):
    """Recorded action inputs, not a planner recipe. No log or live server required."""
    robot = OfflineRobot()
    try:
        # Test fixture initialization only. All subsequent evidence comes from
        # the two rendered RGB-D cameras, jaw feedback and joint encoders.
        robot.reset('gso_semantic_sorting')
        quat = Rotation.from_euler('xyz', [180, 0, 49.8], degrees=True).as_quat(scalar_first=True)
        robot._live.joint('blue_mug_free').qpos[:] = [.0069, -.3658, .028, *quat]
        mj.mj_step(robot.model, robot._live, nstep=350)

        def pose(x, y, z):
            return dict(type='move_pose', arm='right', target_xyz_mm=[x, y, z], target_rpy_deg=[0, 0, 42])

        check = dict(type='assert_grasp', arm='right')
        pick = [grip('right', 'set', opening_mm=32), pose(37.5, -337.5, 146), pose(37.5, -337.5, 21),
                grip('right', 'close'), pose(37.5, -337.5, 138), check]
        picked = segment(robot, photo(robot), pick)
        assert picked.ok and picked.grip_state['right'] == 'holding', picked
        assert picked.steps[3]['contact']['bilateral'] and picked.grasp['payload']['mode'] == 'tracked'
        assert picked.grasp['payload']['samples'] > 0
        for _ in range(500):
            robot._tick()
        reference = robot.sample_joints().carry.payload
        # An occluded observation cannot authorize a move. A pure assertion
        # can still confirm contact and must not lose the original reference.
        hidden = table_views()
        fid = photo(robot)['frame_id']
        carry = pose(14, -189, 138)
        for actions in ([check, carry], [check]):
            req = ProgramRequest(frame_id=fid, actions=actions)
            result = motion_program.run(robot, req, Event(), hidden, preview=False, refresh=lambda: hidden)
            if len(actions) == 2:
                assert result.code == 'PAYLOAD_UNVERIFIED' and result.obstruction['reason'] == 'unmatched'
                assert not result.steps
            else:
                assert result.ok and result.grip_state == picked.grip_state
            assert robot.sample_joints().carry.payload is reference

        frame = photo(robot)
        before = robot.sample_joints()
        original = [check, carry, pose(14, -189, 30), grip('right', 'open'), pose(14, -189, 151)]
        report = segment(robot, frame, original, compare=True, finish='home')
        row, = report.evaluations
        # The real rim blocks opening, not the held object at the first move.
        assert row['code'] == 'OBSTACLE_COLLISION' and row['failed_index'] == 3, row
        assert row['collision']['parts'] == ['right_shank1', 'RGB-D']
        assert not report.steps and robot.sample_joints().carry is before.carry
        np.testing.assert_array_equal(robot.sample_joints().positions, before.positions)
        # Caller chooses greater opening clearance from the same observation.
        # The driver must not invent a different route after a failed preview.
        revised = [check, carry, pose(14, -189, 70), *original[3:]]
        if pause_above_destination:
            mid = segment(robot, frame, revised[:2])
            assert mid.ok and mid.grip_state['right'] == 'holding', mid
            for _ in range(500):
                robot._tick()
            frame = photo(robot)
            revised = [check, *revised[2:]]
        moved = segment(robot, frame, revised, finish='home')
        assert moved.ok and moved.grip_state['right'] == 'empty', moved
        assert moved.steps[-3]['release_check']['ok']
        assert moved.arm_finish['right']['status'] == 'home_verified'
        for _ in range(350):
            robot._tick()
        assert [obj.id for obj in robot.state().objects if obj.released_in_box] == ['blue_mug']
        assert robot.data.body('blue_mug').xmat[8] < -.99
    finally:
        robot.close()
