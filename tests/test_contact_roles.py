"""Permissions are MJCF properties. Catalogue entries and names grant nothing."""
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
from scipy import ndimage

from shared.schemas import RegionRequest
from sim import perception
from sim.robot_assets import MODEL, OUT
from sim.safety import allowed_contacts, contact_error
from tests.rua_trials import OfflineRobot
from tests.test_segmented_program import photo, segment


def _anonymous(tag, size_mm=(62, 32, 40), mass_g=45):
    root = ET.parse(MODEL).getroot()
    for node in root.findall('asset/*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    root.find("keyframe/key[@name='bimanual_handover']").set('name', 'unknown')
    support = root.find("worldbody/body[@name='bin']")
    support.set('name', 'carrier')
    support.set('user', '3')
    ET.SubElement(root.find('worldbody'), 'body', name='fixed_part')
    piece = root.find("worldbody/body[@name='cube']")
    # An adversarial label resembling a robot link is still not part of it.
    piece.set('name', 'left_part')
    geom = piece.find('geom')
    geom.set('name', 'right_part')
    geom.set('type', 'cylinder' if len(size_mm) == 2 else 'box')
    geom.set('size', ' '.join(str(s/2000) for s in size_mm))
    geom.set('mass', str(mass_g/1000))
    if tag is None:
        piece.attrib.pop('user', None)
    else:
        piece.set('user', tag)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))


def test_contact_roles_ignore_task_registry_and_misleading_names():
    robot = OfflineRobot()
    try:
        m = _anonymous('2')
        robot._cache_model('classic', m)
        robot.reset('unknown')
        item, support = m.body('left_part').id, m.body('carrier').id
        assert robot._payloads == robot._targets == {item}
        part, table = m.geom('right_part').id, m.geom('table').id
        assert robot._allowed[table, m.geom_bodyid == support].all()
        for arm in ('left', 'right'):
            pad, shank = (m.geom(arm+suffix).id for suffix in ('_pad1', '_shank1'))
            assert robot._allowed[part, pad] and not robot._allowed[part, shank]
            assert not robot.program_contacts(arm, False)[pad, part]
            assert robot.live_policy(arm, True, False)[pad, part]
            assert not robot._allowed[pad, m.geom_bodyid == support].any()

        # A misleading name on each side of a true arm/obstacle contact
        # must not turn it into inter-arm collision feedback.
        d = robot.data
        d.joint('object').qpos[:3] = d.geom('left_pad1').xpos
        mj.mj_forward(m, d)
        pair = {part, m.geom('left_pad1').id}
        index = next(i for i, row in enumerate(d.contact.geom) if set(row) == pair)
        error = contact_error(m, d, index)
        assert error.code == 'OBSTACLE_COLLISION'
        assert set(error.collision['tcp_mm']) == {'left'}
    finally:
        robot.close()


def test_untagged_free_body_is_not_a_payload_or_contact_target():
    robot = OfflineRobot()
    try:
        m = _anonymous(None)
        robot._cache_model('classic', m)
        robot.reset('unknown')
        assert not robot._payloads and not robot._targets
        i = m.geom('right_part').id
        for arm in ('left', 'right'):
            assert not robot.program_contacts(arm, True)[m.geom(arm+'_pad1').id, i]
    finally:
        robot.close()


def test_roles_reject_uncalibrated_values_and_grants_to_robot_or_fixed_bodies():
    m = _anonymous('2')
    for body, value in (('left_part', .5), ('left_part', 17), ('left_link4', 1), ('world', 1)):
        i = m.body(body).id
        previous = m.body_user[i, 0]
        m.body_user[i, 0] = value
        with pytest.raises(ValueError, match='contact role'):
            allowed_contacts(m)
        m.body_user[i, 0] = previous
    # A pad-only surface may be fixed; a payload must have a free joint.
    m.body_user[m.body('fixed_part').id, 0] = 2
    with pytest.raises(ValueError, match='contact role'):
        allowed_contacts(m)


def _read_top(image):
    """Test client: select a broad level patch; measure pose with no model input."""
    xyz = perception.point_cloud(*image)
    x, y, z = xyz.transpose(2, 0, 1)
    h = np.where((abs(x) < 155) & (abs(y) < 260) & (z > 12) & (z < 86), z, -100.)
    flat = (h > 0) & (ndimage.maximum_filter(h, 3)-ndimage.minimum_filter(h, 3) < 1.)
    inside = ndimage.distance_transform_edt(flat)
    click = np.unravel_index(inside.argmax(), inside.shape)
    assert inside[click] > 4
    patches, _ = ndimage.label(abs(z-z[click]) < 1.)
    points = xyz[patches == patches[click]]
    _, axes = np.linalg.eigh(np.cov(points[:, :2].T))
    yaw = (np.degrees(np.arctan2(*axes[::-1, -1]))+90) % 180-90
    xy = points[:, :2] @ axes
    low, high = xy.min(0), xy.max(0)
    centre = (low+high)/2 @ axes.T
    uv = tuple(map(int, click[::-1]))
    return np.r_[centre, np.median(points[:, 2])/2], float(yaw), float(high[0]-low[0]), uv


def _lift(image):
    xyz, yaw, width, uv = _read_top(image)
    arm = 'left' if xyz[1] > 0 else 'right'

    def move(dz):
        return dict(arm=arm, type='move_pose', target_xyz_mm=(xyz+[0, 0, dz]).tolist(),
                    target_rpy_deg=[0., 0., yaw])

    actions = [dict(arm=arm, type='gripper', action='set', opening_mm=width+23),
               move(60), move(0), dict(arm=arm, type='gripper', action='close'), move(80)]
    return arm, actions, uv


def _place(robot, x, y, angle, size_mm=(62, 32, 40), mass_g=45):
    m = _anonymous('2', size_mm, mass_g)
    robot._cache_model('classic', m)
    robot.reset('unknown')
    d = robot._live
    a = np.radians(angle)/2
    d.joint('object').qpos[:] = [x/1000, y/1000, (size_mm[-1]/2+2)/1000, np.cos(a), 0, 0, np.sin(a)]
    d.joint('bin_joint').qpos[1] = -np.sign(y)*.125
    mj.mj_step(m, d, nstep=260)
    frame = photo(robot)
    request = RegionRequest(frame_id=frame['frame_id'], cam_id='head_overview',
                            roi=[[0, 0], [639, 479]], stride=1)
    return frame, robot.capture_region_depth(request)


@pytest.mark.parametrize('x,y,angle', [(-51, 96, 29), (27, -148, -21)])
def test_depth_only_client_lifts_unregistered_rotated_piece(x, y, angle):
    robot = OfflineRobot()
    try:
        frame, image = _place(robot, x, y, angle)
        arm, actions, _ = _lift(image)
        check = segment(robot, frame, actions, compare=True)
        assert check.evaluations[0]['ok'] and not check.steps
        result = segment(robot, frame, actions)
        assert result.ok and result.grip_state[arm] == 'holding', result
        # Fixture truth only for the final independent check, never the request.
        assert actions[2]['target_rpy_deg'][2] == pytest.approx(angle, abs=2.)
        assert robot.data.joint('object').qpos[2] == pytest.approx(.100, abs=.003)
    finally:
        robot.close()


def test_client_can_observe_the_missing_face_before_committing_a_single_lift():
    from tests.test_analyze_region import analyze
    robot = OfflineRobot()
    try:
        frame, image = _place(robot, -33, -75, 20)
        arm, actions, uv = _lift(image)
        before = segment(robot, frame, actions, compare=True)
        original = before.evaluations[0]['grasp']['payload']
        assert original['reason'] == 'missing_pad_support' and original['pad_cells'][0] == 0
        # Test caller aims between the long axis and the under-observed -Y face.
        # The service receives only the chosen direction, arm and pixel.
        turn = actions[2]['target_rpy_deg'][2]+45.
        seen = analyze(robot, frame['frame_id'], uv, scan='always', arm=arm, view_yaw_deg=turn)
        assert seen.ok and seen.inspection['view_yaw_deg'] == turn, seen
        assert [s['stage'] for s in seen.steps] == ['inspect', 'inspect', 'scan_return']
        assert {s['arm'] for s in seen.steps} == {arm}
        cameras = [v['origin_mm'] for v in seen.inspection['views'][2:]]
        ray = actions[2]['target_xyz_mm']-np.mean(cameras, axis=0)
        assert np.degrees(np.arctan2(ray[1], ray[0])) == pytest.approx(turn, abs=6)
        frame = dict(frame_id=seen.inspection['frame_id'])
        preview = segment(robot, frame, actions, compare=True)
        fresh = preview.evaluations[0]['grasp']['payload']
        assert preview.evaluations[0]['ok'] and fresh['mode'] == 'tracked' and min(fresh['pad_cells']) >= 3
        result = segment(robot, frame, actions)
        assert result.ok and result.grip_state[arm] == 'holding', result
        assert robot.data.joint('object').qpos[2] == pytest.approx(.100, abs=.003)
    finally:
        robot.close()
