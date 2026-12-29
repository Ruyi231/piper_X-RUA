"""Passive holder RGB-D: a new measurement, not a wrist motion or a new grasp."""
from types import SimpleNamespace

import numpy as np
import pytest

from sim import perception
from sim.kinematics import Kinematics, ObservedWorld, measured_fk
from sim.payload import Payload, tcp_frame
from tests import benchmark_unseen as blind
from tests.rua_trials import OfflineRobot
from tests.test_payload import frames, surface
from tests.test_segmented_program import photo


@pytest.mark.parametrize('masked', (False, True))
def test_same_exposure_wrist_obstacle_stays_static_unless_measured_as_robot(masked):
    data = frames()
    eye = np.array([0., 0., .17])
    data.cam = lambda name: SimpleNamespace(xpos=eye, xmat=np.eye(3))
    t = np.diag([1., -1., -1., 1.])
    t[:3, 3] = eye
    depth = np.full((9, 9), np.nan)
    robot = depth.copy()
    depth[4, 4] = .127
    if masked:
        robot[4, 4] = depth[4, 4]
    camera = dict(K=[[100., 0., 4.], [0., 100., 4.], [0., 0., 1.]], T_world_cam=t, robot_depth_m=robot)
    before = ObservedWorld(surface())
    load = Payload.bind(data, 'left', before.points)
    scene = before.resume(data, load, holder_view=('left', (depth, camera)))
    assert scene.payload is not None
    assert len(scene.points) == int(not masked)
    np.testing.assert_allclose(before.points*1000, surface())
    where, basis = tcp_frame(data, 'left')
    error = scene.payload.check_environment(scene, where-[0., 0., .015], basis)
    if masked:
        assert error is None
    else:
        assert error.code == 'OBSTACLE_COLLISION'
        np.testing.assert_allclose(error.collision['xyz_mm'], [0., 0., 43.])


@pytest.mark.parametrize('seed,index', [(70613, 6), (314171, 1), (314171, 21)])
def test_holder_depth_bridges_a_measured_finger_occlusion(seed, index, monkeypatch):
    robot = OfflineRobot()
    captures = []
    try:
        frame, image = blind._place(robot, **list(blind.cases(seed, index+1))[-1])
        initial = robot.data.joint('object').qpos[:3].copy()
        assert 'holder_view' not in robot.skill_views(frame['frame_id'], program=True)[0][1]
        result, lifted = {}, []

        def checkpoint():
            lifted.append(robot.data.joint('object').qpos[2])
            # Planning sensor reads only; no scan, simulation step or reset.
            arm = result['arm']
            before = robot.data
            sample = robot.sample_joints()
            fixed_fk = measured_fk(sample.positions)
            original = perception.capture

            def capture(gl, data, camera, **options):
                if options.get('depth'):
                    captures.append((camera, id(data), options.get('scene_option') is not None))
                return original(gl, data, camera, **options)

            with monkeypatch.context() as ctx:
                ctx.setattr(perception, 'capture', capture)
                views = robot.planning_views()
            assert len({snapshot for _, snapshot, _ in captures}) == 1
            assert [(key, mask) for key, _, mask in captures if key.endswith('_wrist')] == [
                (arm+'_wrist', False), (arm+'_wrist', True)]
            fixed = ObservedWorld.from_views(views)
            assert fixed.resume(fixed_fk, sample.carry.payload).payload is None
            verified = Kinematics(robot, views)
            assert verified.world.payload and verified.world.payload.arm == arm
            assert verified.world.payload.anchor == sample.carry.payload.tree.n
            np.testing.assert_array_equal(before.qpos, robot.data.qpos)
            np.testing.assert_array_equal(before.ctrl, robot.data.ctrl)
            assert robot.data.time == before.time
            assert robot.sample_joints().carry is sample.carry
            # A different wrist, missing mask or stale pose cannot grant motion.
            owner, (depth, camera) = views[0][1]['holder_view']
            assert owner == arm
            assert depth.shape == (480, 640)
            for bad in [('left' if arm == 'right' else 'right', (depth, camera)),
                        (arm, (depth, dict(camera, robot_depth_m=None))),
                        (arm, (depth, dict(camera, K=np.zeros((3, 3))))),
                        (arm, (depth, dict(camera, T_world_cam=np.eye(4))))]:
                changed = [(views[0][0], dict(views[0][1], holder_view=bad)), *views[1:]]
                with pytest.raises(perception.VisionError) as err:
                    Kinematics(robot, changed)
                assert err.value.code == 'SENSOR_ERROR'

        result['code'] = blind.run_case(robot, frame, image, result, checkpoint)
        blind._score(robot, initial, lifted, result)
        assert result['code'] == 'OK', result
        assert 'holder_view' not in robot.planning_views()[0][1]
        assert photo(robot)['grip_state'][result['arm']] == 'empty'
    finally:
        robot.close()
