"""Support and payload may be connected in a metric graph, not rigidly joined."""
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from sim.kinematics import Kinematics, ObservedWorld
from sim.payload import tcp_frame
from sim.scene_builder import MODEL, OUT
from tests.rua_trials import OfflineRobot
from tests.test_payload import frames
from tests.test_segmented_program import photo, segment
from tests.test_serial_program import grip, line


def surfaces(level):
    # A visible vertical strip down to 1 mm above a broad horizontal patch.
    x, y = np.mgrid[-112:113:2, -112:113:2]
    outside = (abs(x) >= 16) | (abs(y) >= 16)
    floor = np.column_stack((x[outside], y[outside], np.full(outside.sum(), level)))
    t, h = np.mgrid[-16:17:2, 1:31:2]
    face = np.column_stack((t.ravel(), np.full(t.size, 16.), level+h.ravel()))
    block = np.unique(np.vstack([face, face*[1, -1, 1], face[:, [1, 0, 2]],
                                 face[:, [1, 0, 2]]*[-1, 1, 1]]), axis=0)
    data = frames()
    data.site('left_tcp').xpos[2] = (level+20)/1000
    return data, floor, block


@pytest.mark.parametrize('level', [32., 205.])
def test_support_is_static_only_existing_normal_separation_is_allowed(level):
    data, floor, block = surfaces(level)
    scene = ObservedWorld(np.vstack((floor, block)))
    picked = scene.pickup(data, 'left', 32.)
    assert picked.payload.tree.n == len(block)
    assert scene.payload is None and scene.support is None
    resumed = scene.resume(data, picked.payload)
    origin, axes = tcp_frame(data, 'left')
    for moving in (picked, resumed):
        np.testing.assert_allclose(moving.points*1000, floor)
        for height in (0., .0005, .012):
            assert moving.payload.check_environment(moving, origin+[0., 0., height], axes) is None
        for offset in ([0., 0., -.0005], [0., .002, 0.], [.005, 0., .0005]):
            error = moving.payload.check_environment(moving, origin+offset, axes)
            assert error.code == 'OBSTACLE_COLLISION' and error.collision['kind'] == 'payload'
    released = picked.release(data, 'left', set())
    assert released.support is None and len(released.points) == len(scene.points)


def test_narrow_rim_is_not_a_support_and_a_nearby_obstacle_stays_static():
    data, floor, block = surfaces(65.)
    strip = floor[abs(floor[:, 0]) <= 18]
    uncertain = ObservedWorld(np.vstack((strip, block)))
    assert uncertain.pickup(data, 'left', 32.) is uncertain
    rim = floor[np.max(abs(floor[:, :2]), axis=1) <= 22]
    enclosed = ObservedWorld(np.vstack((rim, block)))
    assert enclosed.pickup(data, 'left', 32.) is enclosed
    obstacle = [0., 16., 110.]
    world = ObservedWorld(np.vstack((floor, block, obstacle)))
    moving = world.pickup(data, 'left', 32.)
    np.testing.assert_allclose(moving.points*1000, np.vstack((floor, obstacle)))
    origin, axes = tcp_frame(data, 'left')
    error = moving.payload.check_environment(moving, origin+[0., 0., .016], axes)
    assert error.code == 'OBSTACLE_COLLISION' and error.collision['xyz_mm'] == obstacle


def test_two_view_reobserve_before_lifting_from_unregistered_platform():
    # Add a physical platform only to a private fixture, not the FK model.
    root = ET.parse(MODEL).getroot()
    for node in root.findall('asset/*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    ET.SubElement(root.find('worldbody'), 'geom', type='box', pos='0 .115 .02', size='.14 .12 .02')
    robot = OfflineRobot()
    try:
        robot._cache_model('classic', mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode')))
        robot.reset('single_pick_place')
        robot._live.joint('object').qpos[:3] = [0, .1, .062]
        mj.mj_step(robot.model, robot._live, nstep=300)
        pick = [grip('left', 'set', opening_mm=70), line('left', 100, 60), grip('left', 'close')]
        result = segment(robot, photo(robot), pick)
        assert result.ok and result.grasp['payload']['mode'] == 'tracked', result
        views = robot.planning_views()
        original = ObservedWorld.from_views(views)
        ctx = Kinematics(robot, views)
        assert ctx.world.support.level == pytest.approx(.04, abs=.0005)
        assert ctx.world.payload.anchor == result.grasp['payload']['samples']
        # Two large patches register precisely on either side of the gripper.
        # With no evidence for what split them, the same points are ambiguous.
        bare = ObservedWorld(original.points*1000)
        assert bare.resume(ctx.initial, robot.sample_joints().carry.payload) is bare
        floor = original.points[abs(original.points[:, 2]-.04) < .0004]
        assert len(floor) > 1000 and ctx.world.tree.query(floor)[0].max() < 1e-9
        lift = [dict(type='assert_grasp', arm='left'), line('left', 100, 130)]
        moved = segment(robot, photo(robot), lift)
        assert moved.ok and moved.grip_state['left'] == 'holding', moved
        assert moved.arm_finish['left']['xyz_mm'][2] == pytest.approx(130, abs=1.)
    finally:
        robot.close()
