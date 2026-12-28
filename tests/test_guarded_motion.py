"""Agent-chosen guarded motion, independent of task names and scene-specific policies."""
from threading import Event
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest
from pydantic import ValidationError
from scipy.spatial.transform import Rotation

from shared.guarded_contact import ContactLimits, TouchGate
from shared.schemas import ProgramRequest
from sim.contact_motion import _pad_sweep
from sim.ik_solver import pose
from sim.motion_program import run
from sim.scene_builder import MODEL, OUT
from tests.rua_trials import OfflineRobot
from tests.test_contact_tasks import program
from tests.test_skills import centroid


def guarded_program(scene, force=10.):
    actions = program(scene)
    for action in actions:
        if 'surface_xyz_mm' in action:
            action.update(type='move_guarded', force_limit_n=force, contact_radius_mm=47,
                          retract_mm=27 if scene == 'button_sequence' else 18)
    return actions


def submit(robot, fid, actions, preview=False, finish='hold'):
    views = robot.skill_views(fid, program=True)
    request = ProgramRequest(frame_id=fid, actions=actions, finish=finish)
    return run(robot, request, Event(), views, preview=preview, refresh=lambda: views)


def test_touch_gate():
    gate = TouchGate(ContactLimits((0, 0, 0), 15., 2.))
    assert gate.outcome() == 'CONTACT_MISSED'
    for bad in (-1., np.nan, np.inf):
        assert gate.update(bad, .002) == 'SENSOR_ERROR'
    assert gate.update(1., 0) == 'SENSOR_ERROR'
    assert gate.update(.2, .002) is None and gate.outcome() == 'CONTACT_MISSED'
    assert gate.update(1., .002) is None and gate.outcome() == 'RELEASE_FAILED'
    assert gate.update(0., .002) is None and gate.outcome() is None
    assert gate.update(2.01, .002) == 'OBSTACLE_COLLISION'
    for invalid in [dict(force_limit_n=13), dict(retract_mm=0), dict(max_speed_mps=.2),
                    dict(contact_radius_mm=48), dict(target_rpy_deg=[1, 0, 0])]:
        with pytest.raises(ValidationError):
            ProgramRequest(frame_id='x', actions=[dict(guarded_program('push_target')[-1], **invalid)])


@pytest.mark.parametrize('scene', ['push_target', 'rail_slider', 'button_sequence'])
def test_agent_guarded_program(scene):
    robot = OfflineRobot()
    try:
        robot.reset(scene)
        mj.mj_step(robot.model, robot._live, nstep=150)
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        # Do not grant the legacy macros, even on a known station.
        robot.contact_capabilities = {'move_guarded'}
        result = submit(robot, fid, guarded_program(scene), finish='home')
        assert result.ok, result
        assert robot.state().task_success
        strokes = [s['contact'] for s in result.steps if s['stage'] == 'move_guarded']
        assert len(strokes) == (2 if scene == 'button_sequence' else 1)
        assert all(s['released'] and 0 < s['peak_normal_n'] <= s['force_limit_n'] for s in strokes)
    finally:
        robot.close()


def test_guarded_fails_closed_and_stops_before_next_command():
    robot = OfflineRobot()
    try:
        robot.reset('button_sequence')
        _, frame = robot.capture_observation()
        fid = frame['frame_id']
        actions = guarded_program('button_sequence', .5)
        saved = robot.data
        for bad, expected in [(dict(surface_xyz_mm=[0, 0, 170]), 'INSUFFICIENT_POINTS'),
                              (dict(retract_mm=50), 'INVALID_REQUEST'),
                              (dict(surface_xyz_mm=[-45, 83, 48]), 'GRIPPER_CLEARANCE')]:
            failed = submit(robot, fid, actions[:2]+[dict(actions[2], **bad)])
            assert failed.code == expected and not failed.steps, failed
        caps = robot.contact_capabilities
        robot.contact_capabilities = ()
        assert submit(robot, fid, actions).code == 'UNSUPPORTED'
        robot.contact_capabilities = caps
        np.testing.assert_array_equal(saved.qpos, robot.data.qpos)
        failed = submit(robot, fid, actions, finish='home')
        assert failed.code == 'OBSTACLE_COLLISION' and failed.failed_index == 2, failed
        assert len(failed.steps) == 3 and failed.steps[-1]['contact']['peak_normal_n'] > .5
    finally:
        robot.close()


def test_unregistered_layout_from_rgbd_with_agent_tilt_and_opening():
    # A new MJCF fixture and key, without extending the scene registry or the Skill.
    root = ET.parse(MODEL).getroot()
    for node in root.findall('asset/*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    root.find("keyframe/key[@name='single_pick_place']").set('name', 'new_layout')
    root.find(".//geom[@name='orange']").set('size', '.018 .021 .023')
    robot = OfflineRobot()
    try:
        robot._cache_model('classic', mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode')))
        robot.reset('new_layout')
        assert robot.contact_capabilities == {'move_guarded'}
        d = robot._live
        d.joint('object').qpos[:] = [-.03, .110, .025, np.cos(.12), 0, 0, np.sin(.12)]
        mj.mj_step(d.model, d, nstep=250)
        tcp = pose(d, 'left')[0]*1000
        down = np.array([0., 0., -1.])
        assert not _pad_sweep(d, 'left', tcp+20*down, down, 40.)  # between open fingers
        assert _pad_sweep(d, 'left', d.geom('left_pad1').xpos*1000+20*down, down, 40.)
        images, frame = robot.capture_observation(('head_overview', 'table_side'))
        r, g, b = images['head_overview'][0].astype(int).transpose(2, 0, 1)
        uv = centroid((r > 205) & (r-g > 108) & (b < 75))
        fid = frame['frame_id']
        center = np.array(robot.pixel_to_3d('head_overview', *uv, frame_id=fid)['xyz_mm'])
        rpy = [0, 8, 15]
        start = center+[0, 56, -6]
        end = center+[0, -32, -6]
        actions = [dict(arm='left', type='gripper', action='set', opening_mm=4),
                   dict(arm='left', type='move_arc', target_xyz_mm=start, target_rpy_deg=rpy, clearance_mm=25),
                   dict(arm='left', type='move_guarded', surface_xyz_mm=center, target_xyz_mm=end,
                        force_limit_n=12, contact_radius_mm=36, retract_mm=24)]
        saved = robot.data
        pre = submit(robot, fid, actions, preview=True)
        assert pre.ok and not pre.steps, (center, pre)
        np.testing.assert_array_equal(saved.qpos, d.qpos)
        out = submit(robot, fid, actions)
        assert out.ok and out.steps[-1]['contact']['released'], out
        assert out.arm_finish['left']['status'] == 'local_retract'
        # Only the independent evaluator sees simulated ground truth.
        assert d.joint('object').qpos[1] < saved.joint('object').qpos[1]-.025
        xyz, rot = pose(d, 'left')
        np.testing.assert_allclose(xyz*1000, end+[0, 24, 0], atol=2.)
        assert np.rad2deg((rot.inv()*Rotation.from_euler('xyz', rpy, degrees=True)).magnitude()) < 2.
    finally:
        robot.close()


def test_first_contact_region_does_not_authorize_a_second_body(monkeypatch):
    from types import SimpleNamespace
    from sim.mujoco_backend import MuJoCoBimanualBackend

    class Contacts(list):
        geom = [(0, 1), (2, 0)]

    model = SimpleNamespace(geom_bodyid=[0, 1, 2], opt=SimpleNamespace(timestep=.002))
    sensor = SimpleNamespace(_pads={'left': {0}}, _targets={1, 2})
    touch = TouchGate(ContactLimits((0, 0, 0), 10, 4.))
    motion = SimpleNamespace(touch=touch, contact_body=None, arm='left')
    data = SimpleNamespace(model=model, contact=Contacts([SimpleNamespace(pos=np.array([.011, 0, 0]))]))
    monkeypatch.setattr(mj, 'mj_contactForce', lambda m, d, i, w: w.fill(.1))
    sample = MuJoCoBimanualBackend._sample_contact
    assert sample(sensor, data, motion).code == 'OBSTACLE_COLLISION' and motion.contact_body is None
    data.contact[0].pos[:] = 0.
    assert sample(sensor, data, motion).code == 'OBSTACLE_COLLISION' and motion.contact_body == 1
