"""A camera-only client writes two complete programs and chooses its own tilted grasp."""
import json
from pathlib import Path

import numpy as np
from PIL import Image
import pytest

from tests.live import service
from tests.test_skills import centroid


def test_agent_batch_pick_and_place_once(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1]/'skills'/'piperx-rua'))
    import rua
    import receipts
    monkeypatch.setattr(receipts, 'DIRECTORY', tmp_path/'receipts')
    with service(tmp_path/'episodes') as (http, _):
        monkeypatch.setenv('PIPERX_PORT', str(http.base_url.port))
        sends = []
        transport = rua.cli.send

        def send(method, route, body=None, **kw):
            sends.append((route, json.loads(body) if body else None))
            return transport(method, route, body, **kw)

        monkeypatch.setattr(rua.cli, 'send', send)
        photo = rua.call('look')
        assert photo['ok'] and photo['motion_enabled']
        fid = photo['frame_id']
        with Image.open(photo['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        target = centroid((r > 230) & (g < 130) & (b < 50))
        u, v = centroid((r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70))
        region = rua.inspect(fid, target)
        assert region['frame_id'] == fid and region['executed'] is False
        geometry = region['geometry']
        assert not geometry['low_evidence'] and 'grasp_suggestions' not in geometry
        pick = np.mean([geometry['max_mm'], geometry['min_mm']], axis=0)
        pick[2] = geometry['support_mm']+geometry['height_mm']/2
        floor = rua.call('pixel2world', '--cam', 'head_overview', '--frame-id', fid, '--u', u, '--v', v)
        assert floor['valid']
        rim = rua.call('measure', '--frame-id', fid, '--roi', u-54, v-65, u+54, v+65, '--stride', 1)
        drop = np.array(floor['xyz_mm'])
        drop[2] = max(drop[2]+geometry['height_mm']/2, rim['max_mm'][2]+15)

        def plan(pitch):
            def move(xyz):
                return rua.move_pose(xyz.tolist(), [0, pitch, 0])
            actions = [dict(type='gripper', action='set', opening_mm=geometry['span_mm'][1]+28),
                       move(pick+[0, 0, 65]), move(pick), dict(type='gripper', action='close'),
                       move(pick+[0, 0, 102]), move(drop+[0, 0, 90]), move(drop),
                       dict(type='gripper', action='open'), move(drop+[0, 0, 90])]
            return rua.plan(actions, arm='left', finish='home')

        batch = rua.Batch(fid, [plan(0), plan(9)])
        report = batch.compare()
        assert report['executed'] is False and report['passed_indices'] == [0, 1], report
        assert report['evaluations'][1]['runtime_checks'] == ['grasp']
        result = batch.submit(1, authorized=True)
        assert result['ok'] and result['last_stage'] == 'return_home', result
        assert result['arm_finish']['left']['status'] == 'home_verified'
        with pytest.raises(ValueError):
            batch.submit(0, authorized=True)
        assert [s[0] for s in sends] == ['look', 'analyze_region', 'pixel_to_3d', 'measure_geometry',
                                         'compare_programs', 'execute_program']
        assert sends[-1][1] == dict(frame_id=fid, **sends[-2][1]['programs'][1])
        # The operator checks a fresh image; task state is an independent test oracle only.
        after = rua.call('look')
        with Image.open(after['head_path']) as image:
            r, g, b = np.asarray(image, int).transpose(2, 0, 1)
        new_pixel = centroid((r > 230) & (g < 130) & (b < 50))
        assert np.linalg.norm(np.array(new_pixel)-[u, v]) < 32
        assert http.get('/api/state').json()['task_success']
