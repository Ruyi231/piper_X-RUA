"""Export the four unmodified MJPEG payloads and a 2x2 preview after reset."""
from io import BytesIO
from pathlib import Path

from PIL import Image

from shared.schemas import CAMERAS
from .mujoco_backend import MuJoCoBimanualBackend
from .scene_builder import ROOT


def export():
    folder = Path(__file__).resolve().parents[1] / 'docs' / 'cameras'
    folder.mkdir(parents=True, exist_ok=True)
    preview = Image.new('RGB', (1280, 960))
    robot = MuJoCoBimanualBackend()
    try:
        for i, name in enumerate(CAMERAS):
            jpeg = robot.render(name)
            with Image.open(BytesIO(jpeg)) as frame:
                assert frame.size == (640, 480) and frame.format == 'JPEG'
                preview.paste(frame, ((i % 2) * 640, (i // 2) * 480))
            (folder / f'{name}.jpg').write_bytes(jpeg)
    finally:
        robot.close()
    preview.save(ROOT / 'preview.jpg', quality=95, subsampling=0)


if __name__ == '__main__':
    export()
