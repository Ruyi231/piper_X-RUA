"""Walk the RIFF sizes independently of the writer and decode its JPEG byte ranges."""
from io import BytesIO
from pathlib import Path
from struct import iter_unpack, unpack, unpack_from
from unittest.mock import Mock

from PIL import Image
import pytest

from backend.mjpeg_avi import AviWriter


def _jpeg(number, size=(640, 480)):
    with Image.new('RGB', size, (35*number, 70, 150)) as image, BytesIO() as buffer:
        image.paste((240, 210, 30), (0, 0, 15+number, 20))
        image.save(buffer, 'JPEG')
        data = buffer.getvalue()
    # A valid one-byte JPEG comment flips parity regardless of the local encoder.
    if len(data) % 2 != number % 2:
        data = data[:2] + b'\xff\xfe\x00\x03X' + data[2:]
    return data


def _children(data, kind):
    """Offsets here are relative to the parent type, not its length field."""
    assert data[:4] == kind
    pos = 4
    while pos < len(data):
        tag, size = unpack_from('<4sI', data, pos)
        start = pos+8
        end = start+size
        assert pos % 2 == 0 and end <= len(data)
        if size % 2:
            assert data[end:end+1] == b'\0'
        yield tag, start, data[start:end]
        pos = end + size % 2
    assert pos == len(data)


def _verify(data, size, rate, scale, jpegs, ranges):
    assert unpack_from('<4sI', data) == (b'RIFF', len(data)-8)
    hdrl, movi, index = _children(data[8:], b'AVI ')
    assert (hdrl[0], movi[0], index[0]) == (b'LIST', b'LIST', b'idx1')
    main, stream = _children(hdrl[2], b'hdrl')
    assert (main[0], stream[0]) == (b'avih', b'LIST')
    avih = unpack('<14I', main[2])
    largest = max(map(len, jpegs), default=0)
    assert avih[0] == round(1_000_000*scale/rate) and avih[3] & 0x10
    assert avih[4:10] == (len(jpegs), 0, 1, largest, *size)

    header, bitmap = _children(stream[2], b'strl')
    assert (header[0], bitmap[0]) == (b'strh', b'strf')
    assert len(header[2]) == 56 and header[2][:8] == b'vidsMJPG'
    assert unpack_from('<5I', header[2], 20) == (scale, rate, 0, len(jpegs), largest)
    assert unpack_from('<I4h', header[2], 44) == (0, 0, 0, *size)
    assert len(bitmap[2]) == 40
    assert unpack_from('<IiiHH4s', bitmap[2]) == (40, *size, 1, 24, b'MJPG')

    entries = iter_unpack('<4sIII', index[2])
    chunks = _children(movi[2], b'movi')
    for jpeg, location, entry, (tag, start, payload) in zip(jpegs, ranges, entries, chunks, strict=True):
        assert tag == b'00dc' and payload == jpeg
        assert entry == (b'00dc', 0x10, start-8, len(jpeg))
        assert location == (8+movi[1]+start, len(jpeg))


@pytest.mark.parametrize('dimensions, rate, scale', [((), 30000, 1001), ((320, 180), 25, 2)])
def test_mjpeg_structure_and_random_access(tmp_path, dimensions, rate, scale):
    size = dimensions or (640, 480)
    jpegs = [_jpeg(i, size) for i in range(4)]
    path = tmp_path/'frames.avi'
    writer = AviWriter(path, *dimensions)
    ranges = []
    for jpeg in jpegs:
        offset, length = writer.append(jpeg)
        ranges.append((offset, length))
        with path.open('rb') as reader:
            reader.seek(offset)
            assert reader.read(length) == jpeg
    writer.close(rate/scale)
    data = path.read_bytes()
    _verify(data, size, rate, scale, jpegs, ranges)
    writer.close()
    with pytest.raises(ValueError):
        writer.append(jpegs[0])
    assert path.read_bytes() == data

    with path.open('rb') as reader:
        for i in (3, 0, 2, 1, 3):
            offset, length = ranges[i]
            reader.seek(offset)
            raw = reader.read(length)
            assert raw == jpegs[i]
            with Image.open(BytesIO(raw)) as image:
                image.load()
                assert image.format == 'JPEG' and image.size == size


@pytest.mark.parametrize('count, fps', [(0, ()), (0, (0,)), (1, ())])
def test_default_rate_and_empty_avi(tmp_path, count, fps):
    path = tmp_path/'recording.avi'
    writer = AviWriter(path)
    frames = [_jpeg(i) for i in range(count)]
    ranges = [writer.append(frame) for frame in frames]
    writer.close(*fps)
    writer.close(30)
    _verify(path.read_bytes(), (640, 480), 15, 1, frames, ranges)


@pytest.mark.parametrize('stage', ['header', 'short_write', 'flush', 'index', 'seek', 'rewrite'])
def test_io_failure_closes_handle_and_disables_finalization(stage):
    file = BytesIO()
    path = Mock(spec=Path)
    path.open.return_value = file
    fail = Mock(side_effect=OSError('simulated I/O failure'))
    writer = None
    with pytest.raises(OSError):
        if stage == 'header':
            file.write = fail
        writer = AviWriter(path)
        if stage == 'short_write':
            file.write = Mock(return_value=1)
        elif stage == 'flush':
            file.flush = fail
        writer.append(_jpeg(1))
        if stage == 'index':
            file.write = fail
        elif stage == 'seek':
            file.seek = fail
        elif stage == 'rewrite':
            file.write = lambda block: fail() if file.tell() == 0 else BytesIO.write(file, block)
        writer.close()
    assert file.closed
    if writer is not None:
        writer.close()
        with pytest.raises(ValueError):
            writer.append(_jpeg(0))
