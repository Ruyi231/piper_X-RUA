"""Check offline movie timing, bounded writes and publication without launching Edge."""
from io import BytesIO
from struct import unpack_from

import pytest
from PIL import Image

from scripts import export_replay as movie


class Player:
    def __init__(self):
        self.ready = False
        self.times = []

    def evaluate(self, expression, ms):
        assert not self.ready
        self.times.append(ms)

    def wait_for_function(self, predicate):
        assert 'ready()' in predicate
        self.ready = True

    def screenshot(self, **opts):
        assert self.ready and opts['type'] == 'jpeg'
        self.ready = False
        output = BytesIO()
        Image.new('RGB', (movie.WIDTH, movie.HEIGHT), (0, 40*len(self.times), 40)).save(output, 'JPEG')
        return output.getvalue()


def test_export_uses_media_time_and_never_overwrites(tmp_path):
    page = Player()
    target = tmp_path/'clip.avi'
    begin, end = movie.interval(2400, .123, .4, 12)
    assert movie.save_movie(page, target, begin, end, 12) == 4
    assert page.times == [123, 206, 289, 373]
    data = target.read_bytes()
    assert data[:4] == b'RIFF' and data[8:12] == b'AVI '
    main = data.index(b'avih') + 8
    assert unpack_from('<I', data, main)[0] == 83333
    assert unpack_from('<I', data, main+16)[0] == 4
    assert unpack_from('<II', data, main+32) == (1280, 720)
    assert b'idx1' in data
    with pytest.raises(FileExistsError):
        movie.save_movie(page, target, begin, end, 12)
    assert target.read_bytes() == data


def test_export_does_not_publish_broken_video(tmp_path, monkeypatch):
    target = tmp_path/'half.avi'
    page = Player()

    def corrupt_frame(predicate):
        raise RuntimeError('invalid frame')

    monkeypatch.setattr(page, 'wait_for_function', corrupt_frame)
    with pytest.raises(RuntimeError, match='invalid frame'):
        movie.save_movie(page, target, 0, 200, 10)
    monkeypatch.setattr(movie, 'MAX_BYTES', 512)
    with pytest.raises(ValueError, match='768 MiB'):
        movie.save_movie(Player(), target, 0, 200, 10)
    assert not list(tmp_path.iterdir())


def test_export_wont_replace_a_file_created_during_capture(tmp_path, monkeypatch):
    page = Player()
    target = tmp_path/'shared.avi'
    screenshot = page.screenshot

    def race(**opts):
        target.write_bytes(b'another export')
        return screenshot(**opts)

    monkeypatch.setattr(page, 'screenshot', race)
    with pytest.raises(FileExistsError):
        movie.save_movie(page, target, 0, 80, 10)
    assert target.read_bytes() == b'another export'
    assert list(tmp_path.iterdir()) == [target]


@pytest.mark.parametrize('start,end,fps', [
    (0., .1, 0), (0., 1., 16), (-1., None, 12), (1., 1., 12),
    (0., 2.1, 4), (float('nan'), None, 4), (0., float('inf'), 1),
])
def test_invalid_clip_is_rejected_before_opening_browser(start, end, fps):
    with pytest.raises(ValueError):
        movie.interval(2000, start, end, fps)
