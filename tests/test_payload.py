"""Payload geometry is inferred from RGB-D; all real PD motion here is isolated."""
from threading import Event
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from shared.schemas import CompareProgramsRequest, ProgramRequest
from sim import motion_program
from sim.kinematics import ObservedWorld
from sim.payload import Payload, tcp_frame
from tests.rua_trials import OfflineRobot
from tests.test_analyze_region import analyze


def frames():
    def site(x, yaw):
        return SimpleNamespace(xpos=np.array([x, 0., .06]),
                               xmat=Rotation.from_euler('z', yaw, degrees=True).as_matrix())
    sites = {'left_tcp': site(0., 0), 'right_tcp': site(.05, 40)}
    return SimpleNamespace(site=sites.__getitem__)


def surface():
    # A long, asymmetric observed strip with surfaces at both pad faces.
    x, y = np.mgrid[-10:49:2, -16:17:2]
    return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, 58.)))


@pytest.mark.parametrize('sign', [-1, 1])
def test_receiver_stop_ignores_replayed_rays_but_keeps_them_as_obstacles(sign):
    data = frames()
    origin, axes = tcp_frame(data, 'right')

    def stop(points_mm):
        world = origin + (np.asarray(points_mm)*.001) @ axes.T
        load = Payload.bind(data, 'left', world)
        np.testing.assert_allclose(load.points_at(data), world, atol=1e-15)
        return load.receiver_contact(data, 'right')*1000

    patch = [[x, sign*14., z] for x in range(-10, 11, 2) for z in (-4., 0., 4.)]
    both = patch + [[x, -y, z] for x, y, z in patch]
    for copies in (1, 20):
        # A single speck opposite a patch never shortens the FK stroke.
        assert stop(patch + [[0., -sign*14., 0.]]*copies) == 0.
        # Copies of an outlier must not displace the optical width percentile.
        assert stop(both + [[0., sign*25., 0.]]*copies) == pytest.approx(14.)


def test_load_sweeps_into_obstacle_then_changes_hands_without_a_jump():
    data = frames()
    source = surface()
    wall = [0., -48., 58.]
    original = ObservedWorld(np.vstack((source, wall)))
    moving = original.pickup(data, 'left', 32.)
    assert original.payload is None and len(original.points) == len(source)+1
    np.testing.assert_allclose(moving.points*1000, [wall])
    load = moving.payload
    assert load.check_environment(moving, *tcp_frame(data, 'left')) is None
    data.site('left_tcp').xmat = Rotation.from_euler('z', -90, degrees=True).as_matrix()
    hit = load.check_environment(moving, *tcp_frame(data, 'left'))
    assert hit.code == 'OBSTACLE_COLLISION' and hit.collision['kind'] == 'payload'
    np.testing.assert_allclose(hit.collision['xyz_mm'], wall)
    data.site('left_tcp').xpos[2] += .06
    received = moving.release(data, 'left', {'right'})
    assert received.payload.arm == 'right' and moving.payload.arm == 'left'
    np.testing.assert_allclose(received.payload.points_at(data), load.points_at(data), atol=1e-12)
    data.site('right_tcp').xpos[0] += .1
    released = received.release(data, 'right', set())
    assert released.payload is None and len(released.points) == len(original.points)
    assert released.tree.query([.1, -.048, .118])[0] < 1e-9
    assert released.tree.query([.048, 0., .058])[0] > .02
    data.site('left_tcp').xpos[2] = .03
    data.site('left_tcp').xmat = Rotation.from_euler('y', 90, degrees=True).as_matrix()
    assert load.check_environment(moving, *tcp_frame(data, 'left')).code == 'TABLE_COLLISION'


def test_uncertain_identity_never_carves_a_jaw_volume():
    data = frames()
    strip = surface()
    # Separate objects at opposite faces, weak evidence, a narrow bridge to
    # another object, or a broad fixture must not follow the wrist.
    for cloud in (strip[abs(strip[:, 1]) > 6], strip[:10],
                  np.vstack((strip, strip+[61.6, 0, 0])),
                  np.vstack([strip+[x, 0, 0] for x in (0, 60, 120)])):
        world = ObservedWorld(cloud)
        assert world.pickup(data, 'left', 32.) is world
        np.testing.assert_allclose(world.points*1000, cloud)


def test_surface_rejection_reports_geometry_not_a_replacement_action():
    data, points = frames(), surface()
    for cloud, reason in [(points, None), (points[:10], 'sparse_surface'),
                          (points[points[:, 1] < 10], 'missing_pad_support'),
                          (points[abs(points[:, 1]) > 6], 'ambiguous_components')]:
        world = ObservedWorld(cloud)
        detail = {}
        moving = world.pickup(data, 'left', 32., evidence=detail)
        assert (moving is world) == (reason is not None)
        assert detail.get('reason') == reason and set(detail) <= {'pad_cells', 'reason'}
        if reason == 'missing_pad_support':
            assert detail['pad_cells'][0] >= 3 and detail['pad_cells'][1] == 0
        elif reason != 'sparse_surface':
            assert min(detail['pad_cells']) >= 3
        np.testing.assert_allclose(world.points*1000, cloud)


def rotate_plan(yaw, z):
    # Recorded agent-selected waypoints are test fixtures, not a planning rule.
    def move(height, angle):
        return dict(type='move_pose', target_xyz_mm=[-105, 65, height], target_rpy_deg=[0, 0, angle])
    return dict(arm='left', finish='home', actions=[
        dict(type='gripper', action='set', opening_mm=86), move(120, yaw), move(z, yaw),
        dict(type='gripper', action='close'), move(80, yaw), move(80, yaw-90), move(z+5, yaw-90),
        dict(type='gripper', action='open'), move(120, yaw-90)])


def test_rotate_in_place_wrist_scan_geometry_then_contact_execution():
    robot = OfflineRobot()
    try:
        robot.reset('gso_semantic_sorting')
        mj.mj_step(robot.model, robot._live, nstep=250)
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        scan = analyze(robot, meta['frame_id'], (279, 196), scan='auto', arm='left')
        assert scan.ok and len(scan.steps) == 3
        fid = scan.inspection['frame_id']
        views = robot.skill_views(fid, program=True, moving_arms=('left',))
        start = robot.data
        plans = [rotate_plan(y, h) for y, h in [(40, 43), (-40, 43), (35, 46), (-35, 46)]]

        def compare(programs):
            request = CompareProgramsRequest(frame_id=fid, programs=programs)
            result = motion_program.run(robot, request, Event(), views, preview=True, refresh=lambda: views)
            assert result.ok and not result.steps
            return result.evaluations

        rows = compare(plans)
        assert all(row['ok'] and row['grasp']['payload']['mode'] == 'tracked' for row in rows), rows
        # Restore the state just after the rotation. The released snapshot of
        # the first candidate must not leak into the next branch.
        lower = rotate_plan(40, 43)
        lower['actions'][6]['target_xyz_mm'][2] = 35
        good, blocked = compare([plans[0], lower])
        assert good['ok'] and blocked['reused_prefix_steps'] == 6
        assert blocked['code'] == 'TABLE_COLLISION' and blocked['collision']['kind'] == 'payload'
        assert blocked['failed_index'] == 6
        np.testing.assert_array_equal(robot.data.qpos, start.qpos)
        req = ProgramRequest(frame_id=fid, **plans[0])
        views = robot.skill_views(fid, program=True, moving_arm='left')
        result = motion_program.run(robot, req, Event(), views, preview=False, refresh=lambda: views)
        assert result.ok and result.arm_finish['left']['status'] == 'home_verified', result
        assert result.steps[3]['contact']['bilateral'] and result.steps[7]['stage'] == 'open'
        assert result.steps[7]['release_check']['ok']
        assert robot.skill_views(fid, program=True) is None
        # Independent test oracle only; planning and execution receive no object pose.
        end = robot.data
        def rotation(d):
            return Rotation.from_matrix(d.body('blue_mug').xmat.reshape(3, 3))
        delta = rotation(end) * rotation(start).inv()
        assert delta.as_euler('xyz', degrees=True)[2] == pytest.approx(-90, abs=2)
        # The mesh origin is offset from the cylinder axis. Check the same
        # material point on that axis, not the off-axis free joint's origin.
        pivot = np.array(plans[0]['actions'][2]['target_xyz_mm'])/1000
        offset = pivot - start.body('blue_mug').xpos
        actual = end.body('blue_mug').xpos + delta.apply(offset)
        np.testing.assert_allclose(actual[:2], pivot[:2], atol=.002)
    finally:
        robot.close()


@pytest.mark.parametrize('fault, expected', [('obstacle', 'OBSTACLE_COLLISION'), ('missing', 'SENSOR_ERROR'),
                                              ('cancel', 'ESTOP_ACTIVE')])
def test_fresh_depth_can_stop_exit_but_cannot_replace_it(fault, expected):
    from tests.test_serial_program import grip, line
    robot = OfflineRobot()
    try:
        _, meta = robot.capture_observation(('head_overview', 'table_side'))
        fid = meta['frame_id']
        views = robot.skill_views(fid, program=True, moving_arm='left')
        actions = [grip('left', 'set', opening_mm=70), line('left', 100, 20), grip('left', 'close'),
                   line('left', 100, 60), grip('left', 'open'), line('left', 100, 155)]
        req = ProgramRequest(frame_id=fid, actions=actions, finish='home')
        calls = []
        cancel = Event()

        def capture():
            calls.append(robot.read_jaw('left').opening_mm)
            if fault == 'cancel':
                cancel.set()
                raise InterruptedError
            if fault == 'missing':
                return None
            live = robot.planning_views()
            # A new measured obstacle in the middle of the approved vertical
            # exit, not at its start or end. No simulation body is inserted.
            depth, params = live[0]
            point = robot.data.geom('left_pad1').xpos + [0., 0., .048]
            pose = np.asarray(params['T_world_cam'])
            xyz = (point-pose[:3, 3]) @ pose[:3, :3]
            u, v = np.rint((np.asarray(params['K']) @ xyz)[:2]/xyz[2]).astype(int)
            depth[v-1:v+2, u-1:u+2] = xyz[2]
            return live

        result = motion_program.run(robot, req, cancel, views, preview=False, refresh=lambda: views,
                                    release_views=capture)
        assert result.code == expected and result.failure_phase == 'execution', result
        assert len(calls) == 1 and calls[0] > 95 and len(result.steps) == 5
        assert result.steps[-1]['stage'] == 'open' and not result.steps[-1]['release_check']['ok']
        assert result.failed_stage == ('move_linear' if fault == 'obstacle' else 'release_refresh')
        assert result.arm_finish is None and robot.skill_views(fid, program=True) is None
        assert robot.data.site('left_tcp').xpos[2] == pytest.approx(.060, abs=.002)
    finally:
        robot.close()


def test_segment_matches_occluded_load_without_absorbing_static_geometry():
    data = frames()
    strip = surface()
    load = ObservedWorld(strip).pickup(data, 'left', 32.).payload
    wall = [0., -23., 58.]
    partial = strip[strip[:, 1] >= 0]
    world = ObservedWorld(np.vstack((partial, wall)))
    assert world.pickup(data, 'left', 32.) is world  # opposite jaw face hidden
    refreshed = world.resume(data, load)
    np.testing.assert_allclose(refreshed.points*1000, [wall])
    # The anchor is immutable and storage bounded across repeated observations.
    again = world.resume(data, refreshed.payload)
    assert refreshed.payload.tree.n == again.payload.tree.n == len(strip)+len(partial)
    for cloud in (strip[:9], strip+[0, 0, 8], np.vstack([strip+[0, 0, z] for z in (-3., 3.)])):
        uncertain = ObservedWorld(cloud)
        assert uncertain.resume(data, load) is uncertain
