"""Exercise isolated, actuated fixtures with live MJPEG subscribers and recording.

This is a load test, not a runtime policy or a claim of agent task success.
The task-specific waypoints are only imported by tests.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory
from threading import Barrier, Event
from time import perf_counter, sleep

import numpy as np
from PIL import Image

from shared.schemas import CAMERAS
from tests.benchmark import observe, WINDOW
from tests.live import service
from tests.worksite_trials import ROUTES, INSPECTIONS


def trial(client, scene, images, *, capture):
    def post(operation, **body):
        result = client.post('/api/'+operation, json=body, timeout=90).raise_for_status().json()
        assert result['ok'], (operation, result)
        return result

    def look():
        frame = client.get('/api/look', timeout=20).raise_for_status().json()
        assert frame['ok'], frame
        return frame

    post('reset', scene=scene)
    clock, stop = [], Event()
    barrier = Barrier(len(CAMERAS)+1, action=lambda: clock.append(perf_counter()))
    uid = None
    stages = []
    with ThreadPoolExecutor(max_workers=len(CAMERAS)) as pool:
        feeds = {cam: pool.submit(observe, client.base_url.port, cam, barrier, clock, 90, until=stop)
                 for cam in CAMERAS}
        barrier.wait(timeout=30)  # all cameras have already decoded five 640×480 frames
        try:
            sleep(.8)  # let gravity seat the newly reset workpieces
            if capture:
                uid = post('recordings/start')['id']
            for i, actions in enumerate(ROUTES[scene]):
                shot = look()
                if images and i == 0:
                    with Image.open(shot['head_path']) as image:
                        image.save(images/(scene+'.png'))
                fid = shot['frame_id']
                if inspect := INSPECTIONS.get((scene, i)):
                    arm, uv = inspect
                    result = post('analyze_region', frame_id=fid, arm=arm, target_uv=uv, scan='always')
                    assert result['inspection']['baseline_mm'] >= 30
                    fid = result['inspection']['frame_id']
                program = dict(actions=actions, finish='home')
                checked = post('compare_programs', frame_id=fid, programs=[program])
                row, = checked['evaluations']
                assert row['ok'] and not checked['steps'], row
                result = post('execute_program', frame_id=fid, **program)
                assert all(r['status'] == 'home_verified' for r in result['arm_finish'].values())
                load = (row.get('grasp') or {}).get('payload', {})
                stages.append(dict(check_ms=checked['planning_ms'], execute_ms=result['step_ms'], payload=load))
                print(scene, i+1, 'preflight ms', round(checked['planning_ms']), 'execute ms', round(result['step_ms']),
                      'load', load.get('mode', 'n/a'), load.get('reason', ''), flush=True)
            final = look()
            if images:
                for key, suffix in (('head_path', '-end'), ('side_path', '-side')):
                    with Image.open(final[key]) as image:
                        image.save(images/(scene+suffix+'.png'))
            # Completion is a post-run oracle, never a source of coordinates.
            state = client.get('/api/state').raise_for_status().json()
            assert state['task_success'] and all(state['task_checks'].values()), state['task_checks']
        finally:
            try:
                if uid:
                    assert post('recordings/stop')['id'] == uid
            finally:
                clock.append(perf_counter())
                stop.set()
        feeds = {cam: task.result() for cam, task in feeds.items()}
    assert len({len(seq) for seq in feeds.values()}) == 1
    low = min(map(min, feeds.values()))
    means = {cam: round(float(np.mean(seq)), 2) for cam, seq in feeds.items()}
    metrics = dict(wall_s=round(clock[1]-clock[0], 2), window_s=WINDOW, hz=feeds, min_hz=low,
                   mean_hz=means, segments=stages, task_checks=state['task_checks'])
    print(scene, 'wall s', metrics['wall_s'], 'windows', len(feeds[CAMERAS[0]]), 'min Hz', low,
          'mean Hz', means, flush=True)
    if uid:
        take = client.get('/api/recordings/'+uid, timeout=30).raise_for_status().json()
        assert take['status'] == 'ready' and not take['dropped'], (take['error'], take['dropped'])
        assert all(times for times in take['cameras'].values())
        assert len(take['clouds']) >= 2*len(ROUTES[scene])
        assert len([e for e in take['events'] if e.get('submitted_candidate') == 0]) == len(ROUTES[scene])
        metrics.update(recording=uid, bytes=take['bytes'], dropped=take['dropped'], clouds=len(take['clouds']),
                       frame_count={cam: len(times) for cam, times in take['cameras'].items()})
        print('take', uid, 'MiB', round(take['bytes']/2**20, 1), 'clouds', len(take['clouds']),
              'drops', take['dropped'], 'frames', [len(series) for series in take['cameras'].values()], flush=True)
    if low < 10:
        print('slow intervals (start s)', {k: [(i*WINDOW, hz) for i, hz in enumerate(v) if hz < 10]
                                          for k, v in feeds.items()}, flush=True)
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--images', type=Path)
    parser.add_argument('--keep', type=Path, help='output directory for sealed takes (not episodes)')
    parser.add_argument('--report', type=Path, help='new JSON file for per-camera windows and phase timings')
    parser.add_argument('--no-recording', action='store_true', help='compare with live streams alone')
    parser.add_argument('--scenes', nargs='+', choices=tuple(ROUTES), default=list(ROUTES))
    args = parser.parse_args()
    if args.report and args.report.exists():
        parser.error('--report must be a new file')
    for path in (args.images, args.keep):
        if path:
            path.mkdir(exist_ok=True, parents=True)
    measurements = {}
    with TemporaryDirectory(prefix='worksites-') as tmp, service(Path(tmp)/'episodes') as (client, proc):
        for scene in args.scenes:
            proc.cpu_percent()
            metrics = trial(client, scene, args.images, capture=not args.no_recording)
            metrics['cpu_percent'] = proc.cpu_percent()
            measurements[scene] = metrics
            uid = metrics.get('recording')
            if uid and args.keep:
                copytree(Path(tmp)/'recordings'/uid, args.keep/uid)
        memory = proc.memory_info()
        peak = getattr(memory, 'peak_wset', memory.rss)
        print('peak MiB', round(peak/2**20, 1))
        assert peak < 2_000_000_000
    print('PASS: physical task checks, Python service C: write audit, shutdown')
    if args.report:
        args.report.parent.mkdir(exist_ok=True, parents=True)
        with args.report.open('x', encoding='utf-8') as output:
            json.dump(dict(peak_bytes=peak, scenes=measurements), output, ensure_ascii=False, indent=2)
    rates = {scene: row['min_hz'] for scene, row in measurements.items()}
    assert min(rates.values()) >= 10, rates
    print('PASS: four 640×480 feeds, lowest Hz', min(rates.values()))


if __name__ == '__main__':
    main()
