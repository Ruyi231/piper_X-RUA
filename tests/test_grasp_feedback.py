"""Geometry-independent closing checks and the reported real-time CLI incident."""
from threading import Event
from time import sleep

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from shared.schemas import GripperRequest
from sim.grasp_planner import Candidate, closing_risk
from tests.live import service
from tests.rua_trials import OfflineRobot
from tests.test_skills import cli, legacy_grasp


def test_pad_band_and_shoulder_are_checked_in_the_gripper_frame():
    rotation = Rotation.from_euler('xyz', [18., 23., -57.], degrees=True)
    center = np.array([112., -76., 53.])
    grasp = Candidate('body', center[:2], center, rotation, 40., 1., 83.)
    x, sign = np.meshgrid(np.arange(-8, 9), [-1., 1.])

    def section(width, z):
        return center + rotation.apply(np.c_[x.ravel(), sign.ravel()*width/2, np.full(x.size, z)])

    band = section(40, 0)
    assert closing_risk(np.vstack((band, section(40, 25))), grasp) is None
    assert closing_risk(np.vstack((band, section(45, 25))), grasp) == 'shank_clearance'
    assert closing_risk(np.vstack((section(36, 0), section(40, 25))), grasp) == 'uncertain_width'
    assert closing_risk(band[:17], grasp) == 'uncertain_width'


def test_adaptive_close_cannot_push_with_a_shank_or_cross_explicit_floor():
    robot = OfflineRobot()
    try:
        req = GripperRequest(arm='left', action='close')
        d = robot._live
        # Fixture only: place a cube between the shanks, clear of both pads.
        d.joint('object').qpos[:3] = (d.geom('left_shank1').xpos + d.geom('left_shank2').xpos)/2
        mj.mj_forward(robot.model, d)
        before = d.qpos.copy()
        result = robot.gripper(req, Event(), require_load=True, minimum_mm=28.)
        assert result.code == 'OBSTACLE_COLLISION' and 'shank' in result.message
        np.testing.assert_array_equal(before, d.qpos)
        robot.reset('single_pick_place')
        result = robot.gripper(req, Event(), require_load=True, minimum_mm=28.)
        assert result.code == 'GRASP_FAILED' and robot.state().left.jaw_mm >= 27.9
    finally:
        robot.close()


def test_auto_inspect_and_single_close_can_into_box(tmp_path):
    # Reproduce the original clicks only on the freshly reset, disposable server.
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.4)
        frame = cli(http, 'look')
        receipt = legacy_grasp(http, 'tidy_item', brief=True, scan='auto', frame_id=frame['frame_id'],
                               target_uv=[178, 246], destination_uv=[455, 267])
        assert receipt['ok'] and receipt['confirmed'] and receipt['executed']
        result = cli(http, 'diagnostics', receipt['diagnostics_id'])['result']
        assert result['inspection']['reason'] in ('uncertain_width', 'shank_clearance')
        assert sum(s['stage'] == 'inspect' for s in result['steps']) == 2
        close, = [s for s in result['steps'] if s['stage'] == 'close']
        report = close['contact']
        print('measured close', close, 'duration', receipt['duration_s'])
        assert report['bilateral'] and min(report['pad_normal_n']) > .25
        assert report['shank_normal_n'] == 0 and report['peak_penetration_mm'] < 1.
        assert report['outcome'] == 'stable_contact' and report['stop_mm'] == 0.
        assert 0 < close['jaw_mm'] <= report['expected_mm']+2
        objects = http.get('/api/state').json()['objects']
        assert {o['id'] for o in objects if o['released_in_box']} == {'cocoa'}
