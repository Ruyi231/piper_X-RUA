"""One lazy, thread-affine GL context and one reusable RGB buffer."""
from io import BytesIO

import mujoco as mj
import numpy as np
from PIL import Image

from shared.schemas import CameraView

MIRRORED = {'head_overview'}


def arm_depth_options(model):
    """Reserve two normally visible render groups before publishing the new model.

    Only the selected kinematic subtree is projected; no task object poses,
    segmentation labels or hidden surfaces behind an occluder are queried.
    """
    normal = mj.MjvOption()
    groups = np.flatnonzero(normal.geomgroup)
    if len(groups) < 3:
        return {}  # Unfamiliar render layout: keep all measured points.
    # GSO visuals use group 2. Consolidate only default-visible geoms;
    # never enable the invisible collision layers or modify MJCF assets.
    visible = normal.geomgroup[model.geom_group].astype(bool)
    model.geom_group[visible] = groups[0]
    options = {}
    for arm, group in zip(('left', 'right'), groups[1:]):
        root = model.body(arm+'_base_link').id
        descendants = {root}
        for i in range(root+1, model.nbody):
            if model.body_parentid[i] in descendants:
                descendants.add(i)
        model.geom_group[visible & np.isin(model.geom_bodyid, list(descendants))] = group
        opt = mj.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[group] = 1
        opt.sitegroup[:] = 0
        options[arm] = opt
    both = mj.MjvOption()
    both.geomgroup[:] = options['left'].geomgroup | options['right'].geomgroup
    both.sitegroup[:] = 0
    options['both'] = both
    return options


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
        self._stream = None

    def stream(self, snapshot, camera):
        if self._stream is None:
            from .stream_scene import StreamScene
            self._stream = StreamScene(self.gl.model)
        shadows = not camera.endswith('_wrist')
        self._stream.update(self.gl.scene, camera, snapshot, shadows=shadows)
        return self._read(shadows)

    def image(self, data, camera, *, stream=False):
        self.gl.update_scene(data, camera=camera)
        return self._read(not (stream and camera.endswith('_wrist')))

    def _read(self, shadows):
        flags = self.gl.scene.flags
        shadow = mj.mjtRndFlag.mjRND_SHADOW
        previous = bool(flags[shadow])
        # Keep both global shadow views and all stills. Wrist MJPEG only needs
        # contact detail; skip its two redundant full-scene shadow passes.
        if not shadows:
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
