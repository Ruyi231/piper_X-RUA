"""Exercise the default server over HTTP, not a TestClient or a fake driver."""
import json
from concurrent.futures import ThreadPoolExecutor
from time import perf_counter, sleep

import pytest

from shared.schemas import ActionResponse, EpisodeStarted, EpisodeSummary, State
from tests.manual_sequences import actions
from tests.live import service


@pytest.mark.parametrize('scene,bin_y,count', [
    ('single_pick_place', -100, 12),
    ('bimanual_handover', -200, 35),
])
def test_episode(tmp_path, scene, bin_y, count):
    with service(tmp_path) as (client, _):
        def post(path, payload, schema=ActionResponse):
            response = client.post(path, json=payload).raise_for_status()
            return schema.model_validate_json(response.content)

        assert 'Piper X' in client.get('/').raise_for_status().text
        episode = post('/api/episode/start', {'task_name': scene}, EpisodeStarted)
        initial = post('/api/reset', {'scene': scene})
        assert initial.ok and initial.state.scene == scene and not initial.state.in_box
        assert initial.state.object_mm == pytest.approx((0, -bin_y, 20), abs=1)
        trace = list(actions(scene))
        assert len(trace) == count
        lifted = set()
        timings = []
        for index, (route, body) in enumerate(trace):
            started = perf_counter()
            if index == 0:
                # A live client can see intermediate TCP poses before POST returns.
                with ThreadPoolExecutor(max_workers=1) as pool:
                    pending = pool.submit(post, route, body)
                    seen = []
                    while not pending.done() and perf_counter()-started < 1:
                        live = client.get('/api/state').raise_for_status().json()
                        if live['busy'] and 45 < live['left']['xyz_mm'][2] < 115:
                            seen.append(live['left']['xyz_mm'][2])
                        sleep(.005)
                    result = pending.result(timeout=2)
                assert len(seen) >= 2 and seen[0] > seen[-1], seen
            else:
                result = post(route, body)
            timings.append((perf_counter() - started) * 1000)
            assert result.ok and result.code == 'OK', (body, result)
            state = result.state
            assert state.task_success == (index == count - 1)
            arm = body['arm']
            if state.object_mm[2] > 90:
                assert getattr(state, arm).jaw_mm == pytest.approx(40, abs=1)
                lifted.add(arm)
            if scene == 'bimanual_handover' and arm == 'left' and body.get('action') == 'open':
                assert state.object_mm == pytest.approx((0, 0, 20), abs=4)
        assert lifted == ({'left'} if count == 12 else {'left', 'right'})
        final = State.model_validate_json(client.get('/api/state').raise_for_status().content)
        assert final.in_box and final.object_mm == pytest.approx((0, bin_y, 26), abs=5)
        assert min(final.left.jaw_mm, final.right.jaw_mm) > 99
        summary = post('/api/episode/stop', {'success': final.task_success}, EpisodeSummary)
        assert summary.success and summary.success_rate == 1 and not summary.rejected
        assert summary.episode_id == episode.episode_id and summary.total_steps == count + 1
        record = json.loads((tmp_path / f'{episode.episode_id}.json').read_text(encoding='utf-8'))
        assert record['summary'] == summary.model_dump() and record['task_name'] == scene
        assert record['steps'][0]['action'] == 'reset'
        assert record['steps'][-1]['after']['in_box']
        for entry, (path, params) in zip(record['steps'][1:], trace, strict=True):
            assert entry['action'] == path.split('/')[-1]
            assert entry['ok'] and entry['params'].items() >= params.items()
        print(scene, count, 'moves, peak HTTP ms', round(max(timings), 2), 'center', final.object_mm)


def test_motion_diagnostics(tmp_path):
    with service(tmp_path) as (client, _):
        def step(axis, delta, code='OK', arm='left'):
            payload = dict(arm=arm, axis=axis, mode='translate', delta=delta)
            response = client.post('/api/step', json=payload).raise_for_status().json()
            last = response['state']['last_action']
            assert last['code'] == code and last['ok'] == (code in ('OK', 'LIMIT_CLAMPED')), last
            assert all(response[k] == v for k, v in last.items())
            return response

        step('y', -80, arm='right')
        bound = step('y', -80, 'LIMIT_CLAMPED', 'right')
        assert bound['state']['right']['xyz_mm'][1] == pytest.approx(-400, abs=.01)
        limit = step('y', -40, 'WORKSPACE_LIMIT', 'right')
        assert '右臂 Y=-440' in limit['message'] and '-400' in limit['message']
        for field in ('xyz_mm', 'rpy_deg', 'jaw_mm'):
            assert limit['state']['right'][field] == pytest.approx(bound['state']['right'][field], abs=.01)
        step('z', -100)
        step('z', -40, 'LIMIT_CLAMPED')
        assert '指部最低' in step('z', -10, 'TABLE_COLLISION')['message']
        client.post('/api/reset', json={}).raise_for_status()
        for _ in range(3):
            step('x', -100)
        step('y', -100)
        unreachable = step('y', -100, 'IK_UNREACHABLE')
        assert not unreachable['limit_joints'] and unreachable['pos_err_mm'] > 3
        assert unreachable['rot_err_deg'] > 0 and '触限 无' in unreachable['message']
        client.post('/api/reset', json={}).raise_for_status()
        step('z', 100)
        step('z', 100)
        limited = step('z', 100, 'JOINT_LIMIT')
        assert 'left_joint4' in limited['limit_joints'] and limited['pos_err_mm'] > 3
        assert client.get('/api/state').json()['last_action'] == limited['state']['last_action']
    record, = tmp_path.glob('*.json')
    episode = json.loads(record.read_text(encoding='utf8'))
    assert episode['summary']['rejected'] == 4
    assert episode['steps'][-1]['limit_joints'] == limited['limit_joints']


def test_gso_sort_specific_object_and_switch(tmp_path):
    with service(tmp_path) as (client, _):
        def post(route, **params):
            response = client.post('/api/'+route, json=params).raise_for_status()
            result = ActionResponse.model_validate_json(response.content)
            assert result.ok, result
            return result.state

        state = post('reset', scene='gso_semantic_sorting')
        assert [o.id for o in state.objects] == ['cocoa', 'blue_mug', 'orange_figure']
        # Pick the third object, not the legacy object_mm alias, using incremental HTTP commands.
        def move(axis, delta):
            return post('step', arm='right', mode='translate', axis=axis, delta=delta)

        move('y', 20)
        move('z', -80)
        move('z', -40)
        post('gripper', arm='right', action='close')
        lifted = move('z', 80)
        assert lifted.objects[2].xyz_mm[2] > 100 and lifted.object_mm[2] < 50
        move('y', -80)
        move('y', -85)
        move('z', -40)
        post('gripper', arm='right', action='open')
        sleep(.6)
        final = State.model_validate(client.get('/api/state').raise_for_status().json())
        assert final.task_success and final.in_box
        assert [o.id for o in final.objects if o.released_in_box] == ['orange_figure']
        for scene, key in [('gso_bimanual_handover', 'chocolates'), ('single_pick_place', 'cube')]:
            state = post('reset', scene=scene)
            assert state.scene == scene and not state.task_success
            assert [o.id for o in state.objects] == [key]
