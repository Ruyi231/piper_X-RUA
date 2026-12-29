"""Live recording is an optional reader, not a control session or an Episode."""
from io import BytesIO
import json
from threading import Event

from PIL import Image
import pytest

from backend.app import create_app
from backend.mock_backend import MockRobotBackend
from backend import recording_store as store
from shared.schemas import CAMERAS
from tests.test_api import MOVE, command, serve, wait_for


URL = '/api/recordings'


def test_four_way_capture_without_browser_and_safe_playback(tmp_path):
    driver = MockRobotBackend()
    app = create_app(driver, tmp_path/'episodes')
    with serve(app) as http:
        active = app.state.control.recordings
        channels = app.state.control.streams.channels
        assert not (tmp_path/'recordings').exists()
        assert http.get(URL).json() == dict(active=None, recordings=[])
        assert http.post(URL+'/stop').json()['code'] == 'NOT_RECORDING'
        uid = http.post(URL+'/start').json()['id']
        base = URL+'/'+uid
        assert http.get(base).status_code == 404  # incomplete recording
        assert http.post(URL+'/start').json()['code'] == 'ALREADY_RECORDING'
        assert http.get(URL+'/status').json()['active']['id'] == uid
        assert all(c.count == 1 for c in channels.values())
        wait_for(lambda: min(map(len, active.active.times.values())) >= 2)
        with http.stream('GET', '/api/stream/head_overview') as stream:
            incoming = stream.iter_bytes()
            assert next(incoming).startswith(b'--frame')
            assert channels['head_overview'].count == 2
            command(http, 'step', MOVE)
            command(http, 'estop', dict(active=True))
            command(http, 'step', MOVE, 'ESTOP_ACTIVE')
            wait_for(lambda: active.active.samples[-1]['left']['xyz_mm'][0] == 40)
            assert http.post(URL+'/stop').json()['ok']
            assert channels['head_overview'].count == 1  # existing stream stays up
            assert next(incoming)
        wait_for(lambda: all(not c.count for c in channels.values()))
        before = driver.state()
        summary, = http.get(URL).json()['recordings']
        assert summary['status'] == 'ready' and summary['event_count'] == 3
        assert summary['duration_ms'] > 0 and summary['dropped'] == 0
        manifest = http.get(base).raise_for_status().json()
        assert manifest['id'] == uid and manifest['samples'][0]['left']['xyz_mm'][0] == 0
        assert [r['code'] for r in manifest['events']] == ['OK', 'OK', 'ESTOP_ACTIVE']
        for forbidden in ('objects', 'object_mm', 'task_checks', 'task_success', 'notes', 'rgb_path'):
            assert forbidden not in json.dumps(manifest)
        assert set(manifest['cameras']) == set(CAMERAS)
        for camera, clock in manifest['cameras'].items():
            assert clock == sorted(clock) and 0 <= clock[0] < clock[-1] <= summary['duration_ms']
            video = http.get(base+'/video/'+camera).raise_for_status()
            assert video.content[:4] == b'RIFF' and video.content[8:12] == b'AVI '
            assert camera+'.avi' in video.headers['content-disposition']
            for i in (len(clock)-1, 0):
                jpeg = http.get(f'{base}/frames/{camera}/{i}').raise_for_status().content
                assert jpeg in video.content
                with Image.open(BytesIO(jpeg)) as image:
                    assert image.size == (640, 480)
                    image.verify()
        for url in (base+'/video/bad', base+'/frames/table_side/-1', base+'/frames/table_side/999999',
                    base+'/clouds/0', URL+'/..%5Cepisodes', base+'/video/..%5Csummary.json', base+'/events'):
            assert http.get(url).status_code in (404, 422)
        assert driver.state() == before and http.get('/api/state').json()['estop']
    episode, = (tmp_path/'episodes').glob('*.json')
    assert [r['action'] for r in json.loads(episode.read_bytes())['steps']] == ['step', 'estop', 'step']
    # Listing and seeking still work on a new server without any capture.
    with serve(create_app(MockRobotBackend(), tmp_path/'episodes')) as http:
        assert http.get(URL).json()['recordings'] == [summary]
        assert http.get(base+'/frames/head_overview/0').status_code == 200


def test_shutdown_seals_and_closes_all_writers(tmp_path):
    app = create_app(MockRobotBackend(), tmp_path/'episodes')
    with serve(app) as http:
        uid = http.post(URL+'/start').json()['id']
        take = app.state.control.recordings.active
        wait_for(lambda: min(map(len, take.times.values())) > 0)
    assert not take.thread.is_alive() and take.stopping.is_set()
    assert store.catalogue(tmp_path/'recordings')[0]['id'] == uid
    assert len(store.read_frame(tmp_path/'recordings', uid, CAMERAS[-1], 0)) > 500


@pytest.mark.parametrize('case', ['full', 'error', 'deadline'])
def test_auto_stop_never_latches_or_blocks_control(tmp_path, monkeypatch, case):
    if case == 'full':
        monkeypatch.setattr(store, 'MAX_BYTES', 100)
    elif case == 'deadline':
        monkeypatch.setattr(store, 'MAX_SECONDS', .12)
    else:
        def fail(*_):
            raise OSError('simulated write error')
        monkeypatch.setattr(store.AviWriter, 'append', fail)
    app = create_app(MockRobotBackend(), tmp_path/'episodes')
    with serve(app) as http:
        assert http.post(URL+'/start').json()['ok']
        wait_for(lambda: app.state.control.recordings.active is None)
        wait_for(lambda: store.catalogue(tmp_path/'recordings'))
        record, = http.get(URL).json()['recordings']
        assert record['status'] == ('error' if case == 'error' else 'limited')
        assert record['error'] and all(not c.count for c in app.state.control.streams.channels.values())
        assert command(http, 'step', MOVE).left.xyz_mm[0] == 40


def test_writer_stall_cannot_block_emergency_stop_or_grow_memory(tmp_path, monkeypatch):
    stalled, resume = Event(), Event()
    normal = store.AviWriter.append

    def wait(self, jpeg):
        stalled.set()
        assert resume.wait(5)
        return normal(self, jpeg)

    monkeypatch.setattr(store.AviWriter, 'append', wait)
    app = create_app(MockRobotBackend(), tmp_path/'episodes')
    with serve(app) as http:
        http.post(URL+'/start')
        take = app.state.control.recordings.active
        try:
            assert stalled.wait(3)
            for i in range(160):
                take.offer(lambda: None)
            assert take.queue.full() and take.dropped >= 32
            assert command(http, 'estop', dict(active=True)).estop
        finally:
            resume.set()
        assert http.post(URL+'/stop').json()['ok']
        assert http.get(URL).json()['recordings'][0]['dropped'] >= 32


def test_insufficient_storage_fails_closed_without_rendering(tmp_path, monkeypatch):
    monkeypatch.setattr(store, 'RESERVE', 10**18)
    app = create_app(MockRobotBackend(), tmp_path/'episodes')
    with serve(app) as http:
        assert http.post(URL+'/start').json()['code'] == 'RECORDING_UNAVAILABLE'
        assert not app.state.control.streams.tap
        assert http.get(URL).json() == dict(active=None, recordings=[])
