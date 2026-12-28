"""Container extraction: metric RGB-D fixtures and a real loopback CLI round trip."""
from time import sleep

import numpy as np
import pytest
from PIL import Image

from sim.grasp_planner import candidates
from sim.perception import VisionError, segment
from sim.skill_executor import _actions
from sim.trajectory_planner import arc_waypoints
from shared.schemas import TidyRequest
from tests.live import service
from tests.test_skills import centroid, cli, legacy_grasp


def bin_cloud(floor, offset=0, half=83):
    y, x = np.mgrid[-105:106, -105:106]
    radius = np.maximum(abs(x), abs(y))
    z = np.where(radius > half, 0., np.where(radius > half-6, floor+46, floor))
    z[(abs(x-offset) <= 20) & (abs(y) <= 20)] = floor+40
    return np.stack((x, y, z), axis=-1)


@pytest.mark.parametrize('floor,offset', [(6, -18), (12, 12), (20, 0)])
def test_local_floor_and_loaded_arc(floor, offset):
    cloud = bin_cloud(floor, offset)
    uv = (105+offset, 105)
    obj = segment(cloud, uv)
    assert obj.support_mm == floor and obj.rim_mm == floor+46
    assert obj.mask.sum() == 41**2
    np.testing.assert_allclose(np.ptp(obj.points, axis=0), [40, 40, 0])
    grasp = candidates(obj.points, strategy='top', segment=obj)[0]
    assert grasp.xyz[2] == pytest.approx(floor + .52*40)
    req = TidyRequest(frame_id='test', target_uv=uv, destination_uv=(12, 12), clearance_mm=40)
    steps = _actions(req, grasp, np.array([180., 0., 0.]))
    assert steps[0].pre.target_xyz_mm[2] >= obj.rim_mm+35
    arc = steps[3]
    path = arc_waypoints(grasp.xyz/1000, arc.target_xyz_mm, arc.target_rpy_deg, arc.clearance_mm)
    assert path[0].xyz_mm[2] - (grasp.xyz[2]-floor) >= obj.rim_mm+15-1e-6


def test_reject_floor_missing_depth_oversize_and_tight_gripper():
    cloud = bin_cloud(6)
    cloud[110, 110] = np.nan
    for uv in [(52, 105), (110, 110), (105, 24)]:
        with pytest.raises(VisionError) as exc:
            segment(cloud, uv)
        assert exc.value.code == 'SEGMENTATION_FAILED'
    # A continuous lip in the way of both finger pads, even though the
    # object alone is below the width limit and clearly visible.
    tight = segment(bin_cloud(6, half=41), (105, 105))
    with pytest.raises(VisionError) as exc:
        candidates(tight.points, strategy='top', segment=tight)
    assert exc.value.code == 'GRIPPER_CLEARANCE'


def observe(http):
    frame = cli(http, 'observe', '--grid')
    path = frame['cameras']['head_overview']['rgb_path']
    with Image.open(path) as im:
        r, g, b = np.asarray(im, int).transpose(2, 0, 1)
    target = centroid((r > 215) & (g > 200) & (b < 105))
    floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
    return frame['frame_id'], target, floor, path


def test_can_from_box_to_right_table(tmp_path):
    with service(tmp_path/'episodes') as (http, _):
        cli(http, 'reset', '--scene', 'gso_semantic_sorting')
        sleep(.4)
        frame, target, floor, _ = observe(http)
        drop = centroid(floor)
        for source, dest, code in [(drop, target, 'SEGMENTATION_FAILED'),
                                   (target, target, 'INVALID_DESTINATION')]:
            reject = http.post('/api/tidy_item', json=dict(frame_id=frame, target_uv=source,
                                                            destination_uv=dest)).json()
            assert reject['code'] == code and not reject['steps'], reject
        placed = legacy_grasp(http, 'tidy_item', frame_id=frame, target_uv=target, destination_uv=drop)
        assert placed['verification']['confirmed']
        # Clear the head camera's line of sight before the extraction task.
        cli(http, 'move-arc', '--arm', 'right', '--x', 115, '--y', -250, '--z', 190, '--clearance', 20)
        frame, target, floor, path = observe(http)
        dest = (int(np.nonzero(floor)[1].max())+38, centroid(floor)[1]-2)
        result = legacy_grasp(http, 'tidy_item', frame_id=frame, target_uv=target,
                              destination_uv=dest, clearance_mm=40)
        grasp, verdict = result['grasp'], result['verification']
        print('extraction', path, target, dest, grasp, verdict, result['step_ms'])
        assert verdict['confirmed'] and verdict['source_support_mm'] == pytest.approx(6, abs=.5)
        assert grasp['support_mm'] == pytest.approx(6, abs=.5) and 51 <= grasp['rim_mm'] <= 53
        assert 32 <= grasp['width_mm'] <= 40
        assert sum(s['stage'] == 'assert_grasp' for s in result['steps']) == 2
        # Independent oracle only after both actions; never passed to the policy.
        state = http.get('/api/state').json()
        can = next(o for o in state['objects'] if o['id'] == 'cocoa')
        assert not can['in_box'] and can['xyz_mm'][1] < -300, can
