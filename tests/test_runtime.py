"""Admission tests; shadow is a policy over a source, not a live hardware adapter."""
import pytest

from backend.app import create_app, runtime_mode
from backend.mock_backend import MockRobotBackend
from tests.test_api import MOVE, serve


def test_shadow_rejects_every_motion_before_driver(tmp_path, monkeypatch):
    monkeypatch.setenv('PIPERX_RUNTIME', 'shadow')
    driver = MockRobotBackend()
    app = create_app(driver, tmp_path)
    with serve(app) as http:
        before = http.get('/api/state').json()
        assert before['runtime'] == 'shadow' and not before['motion_enabled']
        http.post('/api/mode', json={'control_mode': 'skydive'}).raise_for_status()
        calls = []
        async def unexpected(*args):
            calls.append(args)
        monkeypatch.setattr(app.state.control, '_execute', unexpected)
        target = dict(frame_id='f', target_uv=[10, 20], arm='left')
        for route, body in [('step', MOVE), ('reset', {}), ('gripper', dict(arm='left', action='close')),
                            ('analyze_region', dict(target, scan='auto')),
                            ('compare_programs', dict(frame_id='f', preflight='physics',
                                                      programs=[dict(arm='left', actions=[dict(type='return_home')])])),
                            ('tidy_item', dict(target, destination_uv=[30, 40])),
                            ('execute_program', dict(arm='left', frame_id='f', actions=[dict(type='return_home')]))]:
            response = http.post('/api/'+route, json=body)
            assert response.json()['code'] == 'UNSUPPORTED', response.text
        assert not calls and http.get('/api/state').json()['left'] == before['left']
        assert http.post('/api/estop', json={'active': True}).json()['state']['estop']
        assert http.post('/api/reset', json={}).json()['state']['estop']


@pytest.mark.parametrize('mode', ['real', 'typo', 'SIM', ''])
def test_never_fall_back_to_motion(monkeypatch, mode):
    monkeypatch.setenv('PIPERX_RUNTIME', mode)
    with pytest.raises((RuntimeError, ValueError)):
        runtime_mode()
