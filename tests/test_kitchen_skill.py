"""A test-only RGB-D agent: move a tea canister, then re-localize it to fit its lid."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import NamedTuple

import numpy as np
from PIL import Image
from scipy import ndimage

from tests.live import service


class Top(NamedTuple):
    centre: np.ndarray
    width: float


def _look(rua):
    frame = rua.call('look')
    assert frame['ok'] and frame['runtime'] == 'sim' and frame['motion_enabled'], frame
    assert not frame['busy'] and not frame['estop'] and frame['scene'] == 'kitchen_canister', frame
    assert frame['grip_state'] == dict(left='empty', right='empty', same_load=False), frame
    return frame


def _tops(rua, frame, *names):
    with Image.open(frame['head_path']) as image:
        r, g, b = np.asarray(image, int).transpose(2, 0, 1)
    # The tea canister has a dark disk inside a gold rim, unlike the jars on the rack.
    gold = (r > 110) & (g > 80) & (r-g > 30) & (g-b > 50) & (b < 85)
    masks = {
        'tea': ndimage.binary_fill_holes(gold) & (r < 115) & (b-r >= 6) & (b-r <= 14),
        'knob': (r > 200) & (g < 100) & (b < 55),
        'mat': (r-g > 42) & (g-b > 39) & (b > 70) & (r < 230),
    }
    fid = frame['frame_id']

    def measure(name):
        labels, count = ndimage.label(masks[name], np.ones((3, 3)))
        assert count, f'{name} not visible'
        largest = np.bincount(labels.ravel())[1:].argmax()+1
        component = labels == largest
        rows, cols = np.nonzero(component)
        roi = [int(cols.min()), int(rows.min()), int(cols.max()), int(rows.max())]
        cloud = rua.call('cloud', '--frame-id', fid, '--roi', *roi, '--stride', 1)
        assert cloud['ok'] and cloud['frame_id'] == fid, cloud
        # Join by returned pixel, not array offset: the largest ROI can be downsampled.
        u, v = np.asarray(cloud['uv']).T
        points = np.asarray(cloud['xyz_mm'])[component[v, u]]
        assert len(points) > 60, (name, roi, len(points))
        flat = points[abs(points[:, 2]-np.median(points[:, 2])) < 1]
        assert len(flat) >= .9*len(points), (name, roi, 'no clear top')
        low, high = flat.min(0), flat.max(0)
        return Top((low+high)/2, float(high[1]-low[1]))

    # Freeze once, read both patches concurrently, join before any new look or control.
    with ThreadPoolExecutor(max_workers=len(names)) as pool:
        return list(pool.map(measure, names))


def _place_and_look(rua, frame, source, support):
    arm = 'left' if source.centre[1] > 0 else 'right'
    # Loose items rest on the table (Z=0). Grip below the top edge and leave a
    # small release gap over the freshly measured surface, never the previous aim.
    pick = source.centre - [0, 0, 9]
    drop = support.centre + [0, 0, pick[2]+5]
    rpy = [0, 0, 0]
    actions = [
        dict(type='gripper', action='set', opening_mm=source.width+26),
        rua.move_pose((pick+[0, 0, 45]).tolist(), rpy, max_speed_mps=.35),
        rua.move_pose(pick.tolist(), rpy),
        dict(type='gripper', action='close'),
        dict(type='move_arc', target_xyz_mm=drop.tolist(), target_rpy_deg=rpy, clearance_mm=42),
        dict(type='gripper', action='open'),
    ]
    batch = rua.Batch(frame['frame_id'], [rua.plan(actions, arm=arm, finish='home')])
    report = batch.compare()
    assert report['ok'] and report['executed'] is False and report['passed_indices'] == [0], report
    assert report['evaluations'][0]['runtime_checks'] == ['grasp'], report
    result = batch.submit(0, authorized=True)
    assert result['ok'] and result['executed'] and result['last_stage'] == 'return_home', result
    assert result['arm_finish'][arm]['status'] == 'home_verified', result
    after = _look(rua)
    assert after['frame_id'] != frame['frame_id'] and after['grip_state'] == result['grip_state']
    return after


def test_kitchen_canister_from_fresh_rgbd(tmp_path, monkeypatch):
    skill = Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'
    monkeypatch.syspath_prepend(str(skill))
    import rua
    import receipts
    assert Path(rua.cli.__file__).resolve() == skill/'cli.py'
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path/'receipts')
    monkeypatch.setenv('PIPERX_RUNTIME', 'sim')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        assert rua.call('reset', '--scene', 'kitchen_canister')['ok']
        first = _look(rua)
        tea, mat = _tops(rua, first, 'tea', 'mat')

        second = _place_and_look(rua, first, tea, mat)
        seated, knob = _tops(rua, second, 'tea', 'knob')
        expected = mat.centre + [0, 0, tea.centre[2]]
        assert np.linalg.norm(seated.centre-expected) < 8, (seated, expected)

        final = _place_and_look(rua, second, knob, seated)
        covered, = _tops(rua, final, 'knob')
        expected = seated.centre + [0, 0, knob.centre[2]]
        assert np.linalg.norm(covered.centre-expected) < 8, (covered, expected)

        # Independent oracle, used only after both verified returns and the last RGB-D check.
        state = http.get('/api/state').raise_for_status().json()
        assert state['task_checks'] == {'茶罐归位': True, '罐盖对中': True}
        assert state['task_success']
