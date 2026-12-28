"""Exercise the four new tasks under four simultaneous 640x480 loopback streams."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
from time import perf_counter

import numpy as np
from PIL import Image

from shared.schemas import CAMERAS
from tests.benchmark import WINDOW, observe
from tests.live import service
from tests.test_guarded_motion import guarded_program
from tests.test_task_state import relayout_pixels


SCENARIOS = ('gso_relayout', 'push_target', 'rail_slider', 'button_sequence')


def measure(http, scene, output):
    assert http.post('/api/reset', json={'scene': scene}).raise_for_status().json()['ok']
    clock = []
    barrier = Barrier(len(CAMERAS) + 1, action=lambda: clock.append(perf_counter()))
    windows = 9
    with ThreadPoolExecutor(max_workers=len(CAMERAS)) as pool:
        feeds = {cam: pool.submit(observe, http.base_url.port, cam, barrier, clock, windows)
                 for cam in CAMERAS}
        barrier.wait(timeout=30)
        shot = http.get('/api/look').raise_for_status().json()
        assert shot['ok'], shot
        with Image.open(shot['head_path']) as image:
            if output:
                image.save(output / (scene + '.png'))
            if scene == 'gso_relayout':
                path = '/api/tidy_item'
                req = relayout_pixels(np.asarray(image))
            else:
                # Deterministic load test, not a policy. Pixel-only button test: test_contact_tasks.py.
                path = '/api/execute_program'
                req = dict(actions=guarded_program(scene))
        req.update(frame_id=shot['frame_id'], finish='home')
        result = http.post(path, json=req, timeout=35).raise_for_status().json()
        elapsed = perf_counter() - clock[0]
        assert result['ok'], result
        assert elapsed < windows*WINDOW, (scene, elapsed)
        assert http.get('/api/state').raise_for_status().json()['task_success']
        if scene == 'gso_relayout':
            assert result['verification']['confirmed']
        rates = {cam: task.result() for cam, task in feeds.items()}
    low = min(map(min, rates.values()))
    print(scene, 'look + task (s)', round(elapsed, 2), 'min Hz', low,
          'means', {cam: round(float(np.mean(r)), 2) for cam, r in rates.items()}, flush=True)
    assert low >= 10, rates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path, help='Optional directory for the initial head views')
    output = parser.parse_args().images
    if output:
        output.mkdir(exist_ok=True, parents=True)
    with TemporaryDirectory() as tmp, service(Path(tmp)/'episodes') as (http, proc):
        for scene in SCENARIOS:
            measure(http, scene, output)
        info = proc.memory_info()
        peak = getattr(info, 'peak_wset', info.rss)
        print('peak MiB', round(peak/2**20, 1))
        assert peak < 2_000_000_000
    print('PASS: four-stream tasks, Python service C: write audit, shutdown')


if __name__ == '__main__':
    main()
