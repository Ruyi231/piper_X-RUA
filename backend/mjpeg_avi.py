"""Single-stream AVI 1.0 for already encoded JPEGs. The caller bounds file size."""
from fractions import Fraction
from math import ceil, isfinite
from pathlib import Path
from struct import Struct, pack


_INDEX_ENTRY = Struct('<4sIII')
_AVIF_HASINDEX = 0x10
_AVIIF_KEYFRAME = 0x10


def _chunk(tag, data):
    """Small, fixed-size header chunks only. Never concatenate frame payloads."""
    return pack('<4sI', tag, len(data)) + data


def _write(file, *blocks):
    for block in blocks:
        if file.write(block) != len(block):
            raise OSError('short AVI write')


class AviWriter:
    def __init__(self, path: Path, width: int = 640, height: int = 480):
        if not (0 < width <= 32767 and 0 < height <= 32767):
            raise ValueError('dimensions outside the AVI frame rectangle')
        self._width, self._height = width, height
        self._largest = 0
        self._index = bytearray()
        header = self._header(fps=15, riff_size=0, movi_size=4)
        self._movi = len(header) - 4  # idx1 offsets start at the 'movi' FOURCC
        self._file = path.open('wb')
        try:
            _write(self._file, header)
        except BaseException:
            self._file.close()
            raise

    def _header(self, fps, riff_size, movi_size):
        w, h = self._width, self._height
        count = len(self._index) // _INDEX_ENTRY.size
        rate = Fraction(fps).limit_denominator(1_000_000)
        main = pack('<14I', round(1_000_000 / fps), ceil(self._largest * fps), 0,
                    _AVIF_HASINDEX if riff_size else 0, count, 0, 1, self._largest, w, h, 0, 0, 0, 0)
        # One variable-size video sample per tick; preserve fractional capture rates.
        stream = pack('<4s4sIHH8I4h', b'vids', b'MJPG', 0, 0, 0, 0,
                      rate.denominator, rate.numerator, 0, count, self._largest,
                      0xffffffff, 0, 0, 0, w, h)
        bitmap = pack('<IiiHH4sIiiII', 40, w, h, 1, 24, b'MJPG', w*h*3, 0, 0, 0, 0)
        strl = _chunk(b'LIST', b'strl' + _chunk(b'strh', stream) + _chunk(b'strf', bitmap))
        hdrl = _chunk(b'LIST', b'hdrl' + _chunk(b'avih', main) + strl)
        return (pack('<4sI4s', b'RIFF', riff_size, b'AVI ') + hdrl
                + pack('<4sI4s', b'LIST', movi_size, b'movi'))

    def append(self, jpeg: bytes) -> tuple[int, int]:
        """Return the absolute JPEG byte range (offset, length), excluding header and pad."""
        file = self._file
        try:
            start = file.tell()
            size = len(jpeg)
            _write(file, pack('<4sI', b'00dc', size), jpeg)
            if size & 1:
                _write(file, b'\0')
            file.flush()  # The returned range is readable even before finalization.
            self._index.extend(_INDEX_ENTRY.pack(b'00dc', _AVIIF_KEYFRAME, start-self._movi, size))
            self._largest = max(self._largest, size)
            return start+8, size
        except BaseException:
            # Never finalize an index over a partially written chunk.
            file.close()
            raise

    def close(self, fps: float = 15) -> None:
        """Write the index and patch the header once, releasing the handle even on failure."""
        file = self._file
        if file.closed:
            return
        with file:
            if not isfinite(fps) or fps <= 0:
                if self._index:
                    raise ValueError('fps must be finite and positive')
                fps = 15  # An empty recording may not have a measured rate.
            movi_size = file.tell() - self._movi
            _write(file, pack('<4sI', b'idx1', len(self._index)), self._index)
            riff_size = file.tell() - 8
            file.seek(0)
            _write(file, self._header(fps, riff_size, movi_size))
        self._index.clear()
