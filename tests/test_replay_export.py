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
        self.aligned = []

    def evaluate(self, expression, ms=None):
        if ms is None:
            # The decoded point mask replaces the summary node. Reading
            # layout before the decoder is idle measures the wrong box.
            assert self.ready
            self.aligned.append(self.times[-1])
            return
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


def test_review_inserts_exact_short_response_and_both_same_time_clouds(tmp_path):
    player = Player()
    target = tmp_path/'review.avi'
    # Ordinary 10 Hz playback samples 100, 200. The additional views live
    # between samples, including the last 1 ms of the selected interval.
    moments = [80, 106, 106, 211, 212]
    frames = movie.save_movie(player, target, 100, 212, 10, moments=moments)
    assert player.times == [100, {'index': 1, 'ms': 106}, {'index': 2, 'ms': 106}, 200,
                            {'index': 3, 'ms': 211}]
    assert frames == 2+3*10
    assert player.aligned == [instant for instant in player.times if isinstance(instant, dict)]
    data = target.read_bytes()
    assert unpack_from('<I', data, data.index(b'avih')+8+16)[0] == frames
    start = data.index(b'movi')
    idx = data.rindex(b'idx1')+8
    images = []
    for n in range(frames):
        pos, size = unpack_from('<II', data, idx+16*n+8)
        assert data[start+pos:start+pos+4] == b'00dc'
        images.append(data[start+pos+8:start+pos+8+size])
    assert len(set(images)) == 5
    for first in [1, 11, 22]:
        assert len(set(images[first:first+10])) == 1


@pytest.mark.parametrize('fps', range(1,16))
def test_review_does_not_shift_timestamp_grid_at_any_export_speed(fps):
    times = [0, 1, 10, 999, 1000, 1000, 1001, 1732, 1799, 1800]
    grid = list(movie.review_timeline(10, 1800, fps, times))
    assert [t for t,n in grid if type(t) is int] == [
        10+i*1000//fps for i in range((1790*fps+999)//1000)]
    assert [(t['index'], t['ms'], n) for t,n in grid if isinstance(t, dict)] == [
        (i,ms,fps) for i,ms in enumerate(times) if 10 <= ms < 1800]
    stamps = [t if type(t) is int else t['ms'] for t,n in grid]
    assert stamps == sorted(stamps)


def test_review_cues_keep_original_indices_clip_boundaries_and_last_result():
    assert list(movie.review_timeline(50, 100, 10, [20, 50, 79, 100])) == [
        ({'index': 1, 'ms': 50}, 10), (50, 1), ({'index': 2, 'ms': 79}, 10)]
    assert list(movie.review_timeline(0, 100, 10, [100], include_last=True)) == [
        (0, 1), ({'index': 0, 'ms': 100}, 10)]
    assert list(movie.review_timeline(10, 321, 12, [])) == [(10, 1), (93, 1), (176, 1), (260, 1)]


@pytest.mark.parametrize('bad', [[5, 1], [-1], [True], [None], ['1']])
def test_review_invalid_clock_never_publishes_a_partial_clip(tmp_path, bad):
    with pytest.raises(ValueError):
        movie.save_movie(Player(), tmp_path/'out.avi', 0, 500, 10, moments=bad)
    assert not list(tmp_path.iterdir())


def test_review_disk_limit_includes_repeated_frames(tmp_path, monkeypatch):
    player = Player()
    monkeypatch.setattr(movie, 'MAX_BYTES', 40000)
    with pytest.raises(ValueError, match='768 MiB'):
        movie.save_movie(player, tmp_path/'frozen.avi', 0, 80, 10, moments=[1])
    assert player.times == [0, {'index': 0, 'ms': 1}]
    assert not list(tmp_path.iterdir())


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
