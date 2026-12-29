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


def _anonymous(tag):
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
    piece.find('geom').set('name', 'right_part')
    piece.find('geom').set('size', '.031 .016 .020')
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
    return np.r_[centre, np.median(points[:, 2])/2], float(yaw), float(high[0]-low[0])


def _lift(image):
    xyz, yaw, width = _read_top(image)
    arm = 'left' if xyz[1] > 0 else 'right'

    def move(dz):
        return dict(arm=arm, type='move_pose', target_xyz_mm=(xyz+[0, 0, dz]).tolist(),
                    target_rpy_deg=[0., 0., yaw])

    actions = [dict(arm=arm, type='gripper', action='set', opening_mm=width+23),
               move(60), move(0), dict(arm=arm, type='gripper', action='close'), move(80)]
    return arm, actions


@pytest.mark.parametrize('x,y,angle', [(-51, 96, 29), (27, -148, -21)])
def test_depth_only_client_lifts_unregistered_rotated_piece(x, y, angle):
    robot = OfflineRobot()
    try:
        m = _anonymous('2')
        robot._cache_model('classic', m)
        robot.reset('unknown')
        d = robot._live
        a = np.radians(angle)/2
        d.joint('object').qpos[:] = [x/1000, y/1000, .022, np.cos(a), 0, 0, np.sin(a)]
        d.joint('bin_joint').qpos[1] = -np.sign(y)*.125
        mj.mj_step(m, d, nstep=260)
        frame = photo(robot)
        request = RegionRequest(frame_id=frame['frame_id'], cam_id='head_overview',
                                roi=[[0, 0], [639, 479]], stride=1)
        arm, actions = _lift(robot.capture_region_depth(request))
        check = segment(robot, frame, actions, compare=True)
        assert check.evaluations[0]['ok'] and not check.steps
        result = segment(robot, frame, actions)
        assert result.ok and result.grip_state[arm] == 'holding', result
        # Fixture truth only for the final independent check, never the request.
        assert actions[2]['target_rpy_deg'][2] == pytest.approx(angle, abs=2.)
        assert robot.data.joint('object').qpos[2] == pytest.approx(.100, abs=.003)
    finally:
        robot.close()
