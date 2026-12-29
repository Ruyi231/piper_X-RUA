"""Measure four simultaneous HTTP streams and command round trips on loopback."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection, parse_headers
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier
from time import perf_counter, sleep
from typing import get_args

from PIL import Image

from shared.objects import GSO_LAYOUTS
from shared.schemas import CAMERAS, ActionResponse, Scene
from tests.live import service

WINDOW = 2
WINDOWS = 5


def observe(port, camera, barrier, clock, windows=WINDOWS, *, until=None):
    connection = HTTPConnection('127.0.0.1', port, timeout=10)
    try:
        connection.request('GET', '/api/stream/' + camera)
        stream = connection.getresponse()
        assert stream.status == 200 and 'multipart/x-mixed-replace' in stream.getheader('Content-Type')
        counts = [0] * windows
        for index in range(max(1000, 20*windows*WINDOW)):
            assert stream.readline().startswith(b'--frame')
            headers = parse_headers(stream)
            assert headers.get_content_type() == 'image/jpeg'
            length = int(headers['Content-Length'])
            assert 0 < length < 2_000_000
            jpeg = stream.read(length)
            assert jpeg.startswith(b'\xff\xd8') and jpeg.endswith(b'\xff\xd9')
            assert stream.read(2) == b'\r\n'
            if index < 5:
                with Image.open(BytesIO(jpeg)) as frame:
                    assert frame.size == (640, 480) and frame.convert('L').getextrema()[1] > 20
                if index == 4:
                    barrier.wait(timeout=30)
                continue
            window = int((perf_counter() - clock[0]) / WINDOW)
            if until is not None and until.is_set() and window > 0:
                # Use complete, synchronized windows covering the entire task.
                deadline = int((clock[1]-clock[0])/WINDOW)+1
                if window >= deadline:
                    return [n / WINDOW for n in counts[:deadline]]
            if window >= windows:
                assert until is None, 'scenario exceeded the benchmark time budget'
                return [n / WINDOW for n in counts]
            counts[window] += 1
        raise AssertionError('stream not throttled')
    finally:
        connection.close()


def run_rua(client, start, initial):
    # Exercise every stream during real trajectories, RGB-D acquisition and
    # PNG export. Never count repeated frames from an idle HTTP client.
    x, y, z = initial['left']['xyz_mm']
    moves = 0
    while perf_counter() < start + WINDOW*WINDOWS:
        target = [x+40, y-30, z+20] if moves % 2 == 0 else [x, y, z]
        result = client.post('/api/move_arc', json=dict(arm='left', target_xyz_mm=target,
                                                        clearance_mm=45)).raise_for_status().json()
        assert result['ok'], result
        photo = client.get('/api/observe').raise_for_status().json()
        assert photo['ok'], photo
        pixel = dict(cam_id='head_overview', u=320, v=240, frame_id=photo['frame_id'])
        assert client.post('/api/pixel_to_3d', json=pixel).raise_for_status().json()['valid']
        moves += 1
    print(moves, 'arc + observe + pixel_to_3d cycles')


def run_program(client, start, initial):
    # A calibrated, empty-space repeatability test. No task objects or body poses.
    x, y, z = initial['left']['xyz_mm']
    moves = 0
    worst_gap = 0.
    while perf_counter() < start + WINDOW*WINDOWS:
        frame = client.get('/api/look').raise_for_status().json()
        assert frame['ok'], frame
        actions = [dict(type='move_spline', waypoints=[dict(xyz_mm=[x+20, y, z+30]),
                                                      dict(xyz_mm=[x+40, y-15, z+15])]),
                   dict(type='move_linear', target_xyz_mm=[x, y, z])]
        req = dict(arm='left', frame_id=frame['frame_id'], actions=actions)
        result = client.post('/api/execute_program', json=req).raise_for_status().json()
        assert result['ok'], result
        moves += 1
        worst_gap = max(worst_gap, result['steps'][1]['gap_ms'])
    print(moves, 'look + program cycles; max dispatch gap ms:', worst_gap)


def measure(backend, continuous=False, large=False, scene='single_pick_place', rua=False, skill=False,
            tidy=False, program=False, scan=False):
    continuous = continuous or large
    tidy = tidy or scan
    skill = skill or tidy
    clock = []
    barrier = Barrier(len(CAMERAS) + 1, action=lambda: clock.append(perf_counter()))
    with TemporaryDirectory() as tmp, service(Path(tmp)/'episodes', backend) as (client, proc):
        reset = client.post('/api/reset', json={'scene': scene}).raise_for_status().json()
        assert reset['ok'] and reset['state']['scene'] == scene
        print('scene:', scene)
        initial = client.get('/api/state').raise_for_status().json()
        print('backend:', backend or 'default', 'initial left:', initial['left'])
        idle_cpu = proc.cpu_percent(interval=2)
        if tidy:
            import numpy as np
            from scipy.ndimage import label
            # Image-only stand-in for a VLM, before starting the timed feeds.
            photo = client.get('/api/observe?overlay_grid=false').raise_for_status().json()
            with Image.open(photo['cameras']['head_overview']['rgb_path']) as im:
                r, g, b = np.asarray(im, int).transpose(2, 0, 1)

            def center(mask):
                labels, _ = label(mask)
                y, x = np.where(labels == np.bincount(labels.ravel())[1:].argmax()+1)
                return round(x.mean()), round(y.mean())

            target = ((r > 215) & (g > 200) & (b < 105) if scene in GSO_LAYOUTS else
                      (r > 230) & (g < 130) & (b < 50))
            floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
            tidy_request = dict(scan='always' if scan else 'off', frame_id=photo['frame_id'],
                                target_uv=center(target), destination_uv=center(floor))
        with ThreadPoolExecutor(max_workers=len(CAMERAS)) as pool:
            # A wrist survey and camera return can extend past the standard 10 s.
            # Cover the entire HTTP transaction, not just the initial scan.
            windows = 12 if scan else WINDOWS
            feeds = {cam: pool.submit(observe, client.base_url.port, cam, barrier, clock, windows)
                     for cam in CAMERAS}
            try:
                barrier.wait(timeout=30)
            except Exception:
                for task in feeds.values():
                    if task.done():
                        task.result()
                raise
            proc.cpu_percent()
            times = []
            interval = .06 if continuous else .5
            # Each HTTP reply now includes physical travel. Keep the same
            # measurement window without queuing a backlog of missed requests.
            i = 0
            if tidy:
                result = client.post('/api/tidy_item', json=tidy_request, timeout=35).raise_for_status().json()
                assert result['ok'] and result['verification']['confirmed'], result
                if scan:
                    print('active inspection:', result['inspection'])
                    assert result['inspection']['baseline_mm'] >= 30
                    assert perf_counter()-clock[0] <= windows*WINDOW, 'scan outlasted stream measurement'
                print('tidy ms:', result['step_ms'], 'planning:', result['planning_ms'], result['selected_arm'])
                assert client.get('/api/state').json()['task_success']
            elif skill:
                mug = scene == 'gso_semantic_sorting'
                request = dict(arm='right' if mug else 'left', destination='storage_box',
                               target='blue_mug' if mug else 'orange_cube',
                               grasp_part='handle' if mug else 'auto')
                result = client.post('/api/pick_and_place', json=request, timeout=35).raise_for_status().json()
                assert result['ok'], result
                print('skill ms:', result['step_ms'], 'planning:', result['planning_ms'])
                assert client.get('/api/state').json()['task_success']
            elif program:
                run_program(client, clock[0], initial)
            elif rua:
                run_rua(client, clock[0], initial)
            while not (rua or skill or program) and perf_counter() < clock[0] + WINDOW * WINDOWS:
                sleep(max(0, clock[0] + interval * i - perf_counter()))
                if perf_counter() >= clock[0] + WINDOW * WINDOWS:
                    break
                if large:
                    delta = (80, -80, 40, -40)[i % 4]
                elif continuous:
                    # Keep the arm in motion throughout the measurement window.
                    delta = 4 if i % 12 < 6 else -4
                else:
                    delta = 10 if i % 2 == 0 else -10
                move = dict(arm='left', mode='translate', axis='z', delta=delta)
                start = perf_counter()
                response = client.post('/api/step', json=move).raise_for_status()
                times.append((perf_counter() - start) * 1000)
                result = ActionResponse.model_validate_json(response.content)
                assert result.ok, result
                i += 1
            rates = {cam: task.result() for cam, task in feeds.items()}
        print(f'CPU (one logical core = 100%): idle {idle_cpu:.1f}%, streaming {proc.cpu_percent():.1f}%')
        info = proc.memory_info()
        peak = getattr(info, 'peak_wset', info.rss)
        for cam, values in rates.items():
            print(f'{cam}: {values} Hz; mean={sum(values) / len(values):.2f}')
        print(f'peak={peak/2**20:.1f} MiB')
        if not (rua or skill or program):
            print(f'{len(times)} HTTP actions: max={max(times):.1f} ms, mean={sum(times)/len(times):.1f} ms')
            assert max(times) < 250
        assert min(min(values) for values in rates.values()) >= (10 if scene in GSO_LAYOUTS else 12)
        assert peak < 2_000_000_000
    print('PASS: streams, latency, memory, Python C: write audit, graceful shutdown')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mock', action='store_true')
    parser.add_argument('--continuous', action='store_true')
    parser.add_argument('--large', action='store_true', help='Continuous 80/40 mm round trips')
    parser.add_argument('--scene', choices=get_args(Scene), default='single_pick_place')
    parser.add_argument('--rua', action='store_true')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--skill', action='store_true')
    mode.add_argument('--tidy', action='store_true')
    mode.add_argument('--scan', action='store_true', help='Two wrist viewpoints during a tidy skill')
    mode.add_argument('--program', action='store_true')
    args = parser.parse_args()
    if args.program and (args.mock or args.rua):
        parser.error('--program requires MuJoCo without --rua')
    if (args.skill or args.tidy or args.scan) and (args.scene not in ('single_pick_place', 'gso_semantic_sorting') or args.mock or args.rua):
        parser.error('--skill/--tidy requires MuJoCo single_pick_place or gso_semantic_sorting without --rua')
    measure('mock' if args.mock else None, args.continuous, args.large, args.scene, args.rua, args.skill, args.tidy, args.program, args.scan)
