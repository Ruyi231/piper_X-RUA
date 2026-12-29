"""A paced producer per subscribed camera and one shared thread for all GL calls."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
import logging
from time import monotonic

from shared.schemas import CAMERAS, Camera, RobotBackend

log = logging.getLogger(__name__)
FRAME_INTERVAL = 1 / 15
RETRY_INTERVAL = 0.25
MAX_FAILURES = 3


class Channel:
    def __init__(self):
        self.count = 0
        self.active = asyncio.Event()
        self.updated = asyncio.Event()
        self.frame = None
        self.sequence = 0
        self.failures = 0
        self.generation = 0
        self.fps = self.last = 0.0

    def notify(self):
        self.updated.set()
        self.updated = asyncio.Event()

    def subscribe(self):
        self.count += 1
        self.active.set()

    def unsubscribe(self):
        self.count -= 1
        if not self.count:
            self.active.clear()
            self.clear()

    def publish(self, jpeg):
        now = monotonic()
        if self.last:
            hz = 1 / (now - self.last)
            self.fps = 0.8 * self.fps + 0.2 * hz if self.fps else hz
        self.last = now
        header = f"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n"
        self.frame = header.encode() + jpeg + b"\r\n"
        self.sequence += 1
        self.failures = 0
        self.notify()

    def clear(self):
        self.frame = None
        self.fps = self.last = 0.0
        self.generation += 1
        self.failures = 0
        self.notify()


class Streams:
    def __init__(self, driver: RobotBackend):
        self.driver = driver
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="piper-render")
        self.channels = {name: Channel() for name in CAMERAS}
        self.tap = None
        self.closed = False
        self.tasks = [asyncio.create_task(self._produce(k, v)) for k, v in self.channels.items()]

    @property
    def fps(self) -> float:
        rates = [c.fps for c in self.channels.values() if c.count and monotonic() - c.last < 1]
        return round(sum(rates) / len(rates), 1) if rates else 0.0

    def _render(self, camera):
        # A queued camera can wait behind three other cameras or GL startup.
        # Timestamp the actual render start, not the executor submission.
        if hasattr(self.driver, 'timed_stream_image'):
            return self.driver.timed_stream_image(camera)
        render = getattr(self.driver, 'stream_image', self.driver.render)
        return monotonic(), render(camera)

    def set_tap(self, callback):
        """An optional all-camera subscriber. No second render or JPEG encode."""
        if (self.tap is None) != (callback is None):
            for channel in self.channels.values():
                if callback is None:
                    channel.unsubscribe()
                else:
                    channel.subscribe()
        self.tap = callback

    async def _produce(self, camera, channel):
        loop = asyncio.get_running_loop()
        deadline = 0.
        while not self.closed:
            await channel.active.wait()
            if not channel.count:
                continue
            generation = channel.generation
            try:
                start, jpeg = await loop.run_in_executor(self.worker, self._render, camera)
                if hasattr(self.driver, 'stream_image'):
                    # One in flight per camera. Let GL render the next view
                    # while a CPU worker encodes this private RGB image.
                    jpeg = await asyncio.to_thread(self.driver.encode_stream, jpeg, camera)
                if generation == channel.generation:
                    channel.publish(jpeg)
                    if self.tap is not None:
                        try:
                            self.tap(camera, start, jpeg)
                        except Exception:
                            log.exception('Frame recorder detached')
                            self.set_tap(None)
                del jpeg
            except Exception:
                if generation != channel.generation:
                    continue
                channel.failures += 1
                log.exception("Render failed for %s (%d/%d)", camera, channel.failures, MAX_FAILURES)
                if channel.failures >= MAX_FAILURES:
                    # End existing HTTP streams; a new subscription can try again.
                    channel.clear()
                await asyncio.sleep(RETRY_INTERVAL)
                continue
            # Win32 timer wake-ups can be late by a fraction of a frame. Keep
            # a clock per feed instead of accumulating that drift every frame.
            # Never replay missed frames or burst after reconnect/GL warm-up.
            deadline = max(deadline, start-.006) + FRAME_INTERVAL
            await asyncio.sleep(max(0, deadline - monotonic()))

    async def frames(self, camera: Camera):
        channel = self.channels[camera]
        channel.subscribe()
        generation = channel.generation
        try:
            last = None
            while not self.closed and generation == channel.generation:
                if channel.frame is None or channel.sequence == last:
                    await channel.updated.wait()
                    continue
                last = channel.sequence
                yield channel.frame
        finally:
            channel.unsubscribe()

    async def close(self):
        self.closed = True
        self.set_tap(None)
        for channel in self.channels.values():
            channel.clear()
        for task in self.tasks:
            task.cancel()
        await asyncio.gather(*self.tasks, return_exceptions=True)
        try:
            await asyncio.get_running_loop().run_in_executor(self.worker, self.driver.close)
        finally:
            self.worker.shutdown(wait=True)

