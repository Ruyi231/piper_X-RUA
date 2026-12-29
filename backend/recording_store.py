"""Bounded recording sink. Only its writer thread touches video data on disk."""
from contextlib import ExitStack
import json
import logging
from pathlib import Path
from queue import Empty, Full, Queue
import re
from shutil import disk_usage
from struct import Struct
from threading import BoundedSemaphore, Event, Thread
from time import monotonic
from uuid import uuid4

from shared.schemas import CAMERAS
from .episode_logger import timestamp
from .mjpeg_avi import AviWriter

log = logging.getLogger(__name__)
MAX_SECONDS = 900
MAX_BYTES = 768 * 1024**2  # Per take, combined, below AVI 1.0 single-file limits.
RESERVE = 1024**3
MAX_EVENTS = 2048
FRAME = Struct('<QI')  # absolute JPEG offset, length; constant-time frame seeking
ID = re.compile(r'[a-f0-9]{32}')


def save_json(path, value):
    data = json.dumps(value, separators=(',', ':'), ensure_ascii=False, allow_nan=False).encode('utf8')
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(data)
    tmp.replace(path)
    return len(data)


def sealed(root: Path, uid: str, name: str) -> Path:
    """Only published recordings, exact server-selected file names, no links."""
    if not ID.fullmatch(uid):
        raise FileNotFoundError
    folder = root.resolve() / uid
    path = folder / name
    ready = folder / 'summary.json'
    if (folder.resolve() != folder or ready.resolve() != ready or not ready.is_file()
            or path.resolve() != path or not path.is_file()):
        raise FileNotFoundError
    return path


def catalogue(root):
    rows = []
    if root.is_dir():
        for p in root.iterdir():
            if ID.fullmatch(p.name):
                try:
                    summary = sealed(root, p.name, 'summary.json')
                    rows.append(json.loads(summary.read_bytes()))
                except (OSError, ValueError):
                    continue  # incomplete or unsealed; never expose raw directories
    return sorted(rows, key=lambda row: row['started_at'], reverse=True)


def read_frame(root, uid, camera, index):
    if camera not in CAMERAS or not 0 <= index <= MAX_SECONDS * 60:
        raise FileNotFoundError
    with sealed(root, uid, camera+'.idx').open('rb') as f:
        f.seek(index * FRAME.size)
        row = f.read(FRAME.size)
    if len(row) != FRAME.size:
        raise FileNotFoundError
    offset, size = FRAME.unpack(row)
    if offset > MAX_BYTES or not 4 <= size <= 2_000_000:
        raise FileNotFoundError
    with sealed(root, uid, camera+'.avi').open('rb') as f:
        f.seek(offset)
        jpeg = f.read(size)
    if len(jpeg) != size or not jpeg.startswith(b'\xff\xd8'):
        raise FileNotFoundError
    return jpeg


class Take:
    """One timeline. Enqueueing never waits for disk, encoding or a free queue slot."""

    def __init__(self, root):
        self.id = uuid4().hex
        self.folder = root / self.id
        self.folder.parent.mkdir(parents=True, exist_ok=True)
        if disk_usage(root).free < RESERVE:
            raise OSError('low disk space')
        self.folder.mkdir()
        self.started_at = timestamp()
        self.start = monotonic()
        self.end = None
        self.bytes = self.dropped = 0
        self.status = 'recording'
        self.error = ''
        self.queue = Queue(maxsize=128)
        self.large = BoundedSemaphore(4)
        self.exposure = None  # at most one registered RGB frame, never serialized
        self.comparison = None  # latest frame token + comparison, worker only
        self.stopping = Event()
        self.thread = Thread(target=self._write, name='piper-recorder', daemon=True)
        self.times = {camera: [] for camera in CAMERAS}
        self.video, self.index = {}, {}
        self.samples, self.clouds, self.events = [], [], {}
        self.thread.start()

    def ms(self, t=None):
        return max(0, round(((t if t is not None else self.end or monotonic())-self.start)*1000))

    def summary(self):
        return dict(id=self.id, started_at=self.started_at, duration_ms=self.ms(),
                    status=self.status, error=self.error, dropped=self.dropped, bytes=self.bytes,
                    event_count=len(self.events), cloud_count=len(self.clouds))

    def stop(self):
        if not self.stopping.is_set():
            self.end = monotonic()
            self.stopping.set()

    def offer(self, method, *args):
        if self.stopping.is_set():
            return False
        try:
            self.queue.put_nowait((method, args))
            return True
        except Full:
            self.dropped += 1
            return False

    def observation(self, method, *args):
        """Separate cap for references to full RGB-D exposures (many MiB)."""
        if not self.large.acquire(blocking=False):
            self.dropped += 1
            return

        def consume():
            try:
                method(self, *args)
            finally:
                self.large.release()

        if not self.offer(consume):
            self.large.release()

    def frame(self, camera, start, jpeg):
        if start >= self.start:
            self.offer(self._append, camera, self.ms(start), jpeg)

    def _append(self, camera, t, jpeg):
        offset, length = self.video[camera].append(jpeg)
        self.index[camera].write(FRAME.pack(offset, length))
        self.times[camera].append(t)
        self.bytes += length + 24 + length % 2 + FRAME.size

    def _close_camera(self, camera):
        times = self.times[camera]
        # AVI is constant-rate; the viewer uses the original per-frame clocks.
        fps = (len(times)-1)*1000/(times[-1]-times[0]) if len(times)>1 and times[-1]>times[0] else 15
        self.video[camera].close(min(60., fps))

    def _drain(self):
        check = self.start
        while not self.stopping.is_set() or not self.queue.empty():
            try:
                method, args = self.queue.get(timeout=.08)
            except Empty:
                continue
            try:
                method(*args)
            except OSError:
                raise
            except Exception:
                log.exception('Discarded invalid recording item')
                self.dropped += 1
            if self.bytes >= MAX_BYTES or len(self.events) >= MAX_EVENTS:
                self.error = '达到单次录制上限，已自动保存'
                self.stop()
                break
            now = monotonic()
            if now >= check:
                check = now+3
                if disk_usage(self.folder).free < RESERVE:
                    self.error = '磁盘空间不足，已自动保存'
                    self.stop()
                    break

    def _write(self):
        try:
            with ExitStack() as stack:
                for key in CAMERAS:
                    self.video[key] = AviWriter(self.folder / (key+'.avi'))
                    stack.callback(self._close_camera, key)
                    self.index[key] = stack.enter_context((self.folder / (key+'.idx')).open('wb'))
                self._drain()
        except Exception:
            log.exception('Recording failed; control is unaffected')
            self.error = '录像写入失败，部分画面可能缺失'
            self.stop()
            self.status = 'error'
        self.exposure = self.comparison = None
        try:
            if self.status != 'error':
                self.status = 'limited' if self.error else 'ready'
            events = list(self.events.values())
            self.clouds.sort(key=lambda cloud: cloud['t_ms'])
            for entry in events:
                entry.setdefault('end_ms', self.ms())
            manifest = dict(**self.summary(), version=1, cameras=self.times,
                            samples=self.samples, clouds=self.clouds, events=events)
            save_json(self.folder / 'manifest.json', manifest)
            # The listing file is also the publication barrier.
            save_json(self.folder / 'summary.json', self.summary())
        except Exception:
            self.status, self.error = 'error', '录像索引保存失败'
            log.exception('Could not publish recording')
        finally:
            self.stop()
