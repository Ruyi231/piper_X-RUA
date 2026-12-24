"""One lazy, thread-affine GL context and one reusable RGB buffer."""
from io import BytesIO

import mujoco as mj
import numpy as np
from PIL import Image

from shared.schemas import CameraView

MIRRORED = {'head_overview'}


def camera_views(data):
    """MuJoCo camera local +X/+Y/-Z -> displayed right/down/forward."""
    views = {}
    for name in ('head_overview', 'table_side'):
        camera = data.cam(name)
        x, y, z = camera.xmat.reshape(3, 3).T
        views[name] = CameraView(origin_mm=camera.xpos * 1000,
                                 right=-x if name in MIRRORED else x, down=-y, forward=-z)
    return views


class CameraRenderer:
    def __init__(self, model):
        self.gl = mj.Renderer(model, height=480, width=640, max_geom=max(192, model.ngeom + 32))
        for flag in (mj.mjtRndFlag.mjRND_REFLECTION,
                     mj.mjtRndFlag.mjRND_FOG):
            self.gl.scene.flags[flag] = False
        self.gl.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = True
        self.gl.scene.flags[mj.mjtRndFlag.mjRND_SKYBOX] = True
        self.rgb = np.empty((480, 640, 3), dtype=np.uint8)

    def image(self, data, camera, *, stream=False):
        self.gl.update_scene(data, camera=camera)
        flags = self.gl.scene.flags
        shadow = mj.mjtRndFlag.mjRND_SHADOW
        previous = bool(flags[shadow])
        # Keep both global shadow views and all stills. Wrist MJPEG only needs
        # contact detail; skip its two redundant full-scene shadow passes.
        if stream and camera.endswith('_wrist'):
            flags[shadow] = False
        try:
            self.gl.render(out=self.rgb)
        finally:
            flags[shadow] = previous
        # RGB must not alias the next camera's reusable GL buffer.
        return Image.frombytes('RGB', (640, 480), self.rgb)

    def render(self, data, camera):
        return self.encode(self.image(data, camera), camera)

    @staticmethod
    def encode(image, camera):
        out = BytesIO()
        # Rear mount: preserve operator left/right without changing physical axes.
        if camera in MIRRORED:
            image = image.transpose(Image.Transpose.FLIP_LEFT_RIGHT)
        image.save(out, format='JPEG', quality=78)
        return out.getvalue()

    def close(self):
        self.gl.close()
