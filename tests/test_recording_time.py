"""A delayed recorder may miss evidence, but it must not predict the future."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import json
from threading import Event
from time import monotonic
from types import SimpleNamespace

import pytest

from backend import recordings
from backend.streams import Streams


@pytest.mark.parametrize('mode', ['telemetry', 'state'])
def test_delayed_pool_never_backdates_feedback_to_submission(tmp_path, mode):
    # One queued sample, real recorder and disk writer, no camera or controller.
    async def run():
        loop = asyncio.get_running_loop()
        pool = ThreadPoolExecutor(max_workers=1)
        loop.set_default_executor(pool)
        gate = Event()
        readings = []

        def feedback():
            readings.append(monotonic())
            return {'left': {'jaw_mm': 42}, 'right': {'jaw_mm': 57}}

        if mode == 'telemetry':
            driver = SimpleNamespace(telemetry=feedback)
        else:
            def state():
                arms = {key: SimpleNamespace(model_dump=lambda arm=a: arm) for key, a in feedback().items()}
                return SimpleNamespace(**arms, skill=None, trajectory=None)
            driver = SimpleNamespace(state=state)

        recorder = recordings.Recordings(SimpleNamespace(driver=driver, set_tap=lambda _: None), tmp_path)
        assert (await recorder.start())['ok']
        take = recorder.active
        # start() queued the async sampler; occupy its sole worker before
        # yielding the loop. The first measured width exists only after gate.
        busy = loop.run_in_executor(None, gate.wait, 5.)
        try:
            await asyncio.sleep(.055)
            assert not busy.done() and not readings
            gate.set()
            for _ in range(200):
                if take.samples:
                    break
                await asyncio.sleep(.01)
        finally:
            gate.set()
            await recorder.stop()
        manifest = json.loads((take.folder / 'manifest.json').read_bytes())
        first = manifest['samples'][0]
        assert first['left']['jaw_mm'] == 42
        assert take.ms(readings[0]) <= first['t_ms'] <= manifest['duration_ms']
        assert all(a['t_ms'] <= b['t_ms'] for a, b in zip(take.samples, take.samples[1:]))
        assert not manifest['dropped']

    asyncio.run(run())


def test_mujoco_clocks_are_bound_to_locked_snapshots_not_fk_or_gl(monkeypatch):
    from sim import mujoco_backend
    from tests.rua_trials import OfflineRobot

    robot = OfflineRobot()
    try:
        stamps = []

        def clock():
            assert robot._lock.locked()
            stamps.append(monotonic())
            return stamps[-1]

        monkeypatch.setattr(mujoco_backend, 'monotonic', clock, raising=False)
        stamp, sample = recordings._sample(robot)
        assert stamp == stamps[0] and set(sample) == {'left', 'right'}
        assert robot.telemetry() == sample  # unchanged non-recording API

        image = object()

        profiles = []

        def render(snapshot, camera, *, adaptive):
            profiles.append(adaptive)
            assert not robot._lock.locked() and camera == 'table_side'
            assert snapshot[0] == robot._live.time
            return image

        monkeypatch.setattr(robot, '_graphics', lambda _: SimpleNamespace(stream=render))
        stamps.clear()
        stamp, frame = Streams._render(SimpleNamespace(driver=robot), 'table_side')
        assert stamps == [stamp] and frame is image
        assert robot.stream_image('table_side') is image
        assert profiles == [True, False]
    finally:
        robot.close()
