"""Opt-in local capture. No motion, render, observation-token or episode ownership."""
import asyncio
import logging
from time import monotonic

from fastapi import HTTPException
from fastapi.responses import FileResponse, Response

from shared.schemas import Camera
from . import recording_store as store, replay_data

log = logging.getLogger(__name__)


def _sample(driver):
    # Keep the preview independent of scene scores and simulator object state.
    if hasattr(driver, 'timed_telemetry'):
        return driver.timed_telemetry()
    # A driver without an acquisition clock can only attest to the reading
    # once it returns. Stamp that here, not on the event loop before queuing.
    if hasattr(driver, 'telemetry'):
        sample = driver.telemetry()
        return monotonic(), sample
    state = driver.state()
    captured = monotonic()
    arms = {a: getattr(state, a).model_dump() for a in ('left', 'right')}
    if state.skill:
        arms.update(stage=state.skill.stage, arm=state.skill.arm, step=state.skill.index)
    elif state.trajectory:
        arms.update(stage='trajectory', arm=state.trajectory.arm, progress=state.trajectory.progress)
    return captured, arms


class Recordings:
    def __init__(self, streams, root):
        self.streams = streams
        self.root = root
        self.active = self.sampler = None
        self.lock = asyncio.Lock()

    async def start(self):
        async with self.lock:
            if self.active:
                return dict(ok=False, code='ALREADY_RECORDING', message='正在录制', id=self.active.id)
            try:
                take = await asyncio.to_thread(store.Take, self.root)
            except OSError:
                log.exception('Recording unavailable')
                return dict(ok=False, code='RECORDING_UNAVAILABLE', message='请检查录像目录权限和磁盘空间（需预留 1 GiB）')
            self.active = take
            self.streams.set_tap(take.frame)
            self.sampler = asyncio.create_task(self._sample_loop(take))
            return dict(ok=True, code='OK', id=take.id)

    async def _sample_loop(self, take):
        while self.active is take and not take.stopping.is_set():
            now = monotonic()
            if now-take.start >= store.MAX_SECONDS:
                take.error = '达到录制时长上限，已自动保存'
                break
            try:
                captured, sample = await asyncio.to_thread(_sample, self.streams.driver)
                take.offer(take.samples.append, dict(t_ms=take.ms(captured), **sample))
            except Exception:
                log.exception('Skipped recording sample')
                take.dropped += 1
            await asyncio.sleep(max(.005, now+.05-monotonic()))
        if self.active is take:
            await self.stop(take)

    async def stop(self, expected=None):
        async with self.lock:
            take = self.active
            if not take or (expected is not None and take is not expected):
                return dict(ok=False, code='NOT_RECORDING', message='没有进行中的录制')
            self.active = None
            self.streams.set_tap(None)
            take.stop()
            if self.sampler is not asyncio.current_task():
                self.sampler.cancel()
                await asyncio.gather(self.sampler, return_exceptions=True)
            self.sampler = None
            await asyncio.to_thread(take.thread.join)
            ok = take.status != 'error'
            return dict(ok=ok, code='OK' if ok else 'RECORDING_ERROR', message=take.error, id=take.id)

    def begin(self, start, entry):
        take = self.active
        if take:
            origins = {a: entry['before'][a]['xyz_mm'] for a in ('left', 'right')}
            take.offer(replay_data.begin, take, start, entry['action'], entry['params'], origins)

    def finish(self, start, entry, result):
        take = self.active
        if take and start >= take.start:
            take.offer(replay_data.complete, take, start, take.ms(), entry['action'], result)

    def exposure(self, start, frame):
        take = self.active
        if take and start >= take.start:
            take.observation(replay_data.exposure, start, frame)

    def depth(self, start, source, views, *, region=None, inspection=None):
        take = self.active
        if take and start >= take.start and views:
            # Use only registered colour, not a nearby JPEG from a live feed.
            captured_ms = take.ms()
            take.observation(replay_data.depth, start, captured_ms, source, views, region, inspection)
            return captured_ms

    def previews(self, start, trace, captured_ms):
        take = self.active
        if take and start >= take.start and trace is not None:
            take.offer(replay_data.add_previews, take, start, trace, captured_ms)

    def new_trace(self):
        take = self.active
        factory = getattr(self.streams.driver, 'new_control_trace', None)
        if take and factory:
            try:
                return factory()
            except Exception:
                log.exception('Skipped path capture')
                take.dropped += 1
        return None


def install(api):
    def recorder():
        return api.state.control.recordings

    def path(uid, name):
        try:
            return store.sealed(recorder().root, uid, name)
        except (OSError, RuntimeError):
            raise HTTPException(404, 'Recording not found') from None

    @api.get('/api/recordings')
    async def listing():
        r = recorder()
        records = await asyncio.to_thread(store.catalogue, r.root)
        return dict(active=r.active.summary() if r.active else None, recordings=records)

    @api.get('/api/recordings/status')
    async def status():
        take = recorder().active
        return dict(active=take.summary() if take else None)

    @api.post('/api/recordings/start')
    async def start():
        return await asyncio.shield(recorder().start())

    @api.post('/api/recordings/stop')
    async def stop():
        return await asyncio.shield(recorder().stop())

    @api.get('/api/recordings/{uid}')
    def manifest(uid: str):
        return FileResponse(path(uid, 'manifest.json'), media_type='application/json')

    @api.get('/api/recordings/{uid}/video/{camera}')
    def video(uid: str, camera: Camera):
        return FileResponse(path(uid, camera+'.avi'), filename=f'{uid}-{camera}.avi',
                            media_type='video/x-msvideo')

    @api.get('/api/recordings/{uid}/frames/{camera}/{index}')
    def frame(uid: str, camera: Camera, index: int):
        try:
            return Response(store.read_frame(recorder().root, uid, camera, index),
                            media_type='image/jpeg', headers={'Cache-Control': 'private, max-age=3600'})
        except (OSError, RuntimeError):
            raise HTTPException(404, 'Frame not found') from None

    @api.get('/api/recordings/{uid}/clouds/{index}')
    def cloud(uid: str, index: int):
        return FileResponse(path(uid, f'cloud-{index}.json'), media_type='application/json')

    @api.get('/api/recordings/{uid}/points/{index}')
    def points(uid: str, index: int):
        data = replay_data.ply(path(uid, f'cloud-{index}.json'))
        return Response(data, media_type='application/octet-stream',
                        headers={'Content-Disposition': f'attachment; filename="{uid}-{index}.ply"'})

    @api.get('/api/recordings/{uid}/observations/{number}/{camera}')
    def snapshot(uid: str, number: int, camera: Camera):
        return FileResponse(path(uid, f'snap-{number}-{camera}.png'), media_type='image/png')
