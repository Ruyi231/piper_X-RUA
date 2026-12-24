"""RGB-D camera geometry. Camera/world translations and optical depths use metres."""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy import ndimage
from PIL import Image, ImageDraw, ImageFont

from .camera_renderer import MIRRORED


def calibration(gl, cam_id):
    # Read the actual asymmetric OpenGL frustum, not just nominal fovy. Integer
    # pixels denote centres. Keep the optical frame right-handed; reflection is
    # encoded by a signed fx in the displayed image's K, never in the pose.
    left, right = gl.scene.camera
    scale = 480 / (left.frustum_top - left.frustum_bottom)
    focal = scale * left.frustum_near
    cx = 319.5 - scale*(left.frustum_center + right.frustum_center)/2
    cy = scale * left.frustum_top - .5
    mirrored = cam_id in MIRRORED
    K = [[-focal if mirrored else focal, 0., 639-cx if mirrored else cx],
         [0., focal, cy], [0., 0., 1.]]
    T = np.eye(4)
    T[:3, :3] = np.column_stack([np.cross(left.forward, left.up), -left.up, left.forward])
    T[:3, 3] = (left.pos+right.pos)/2
    return dict(K=K, T_world_cam=T.tolist(), mirrored=mirrored, width=640, height=480)


def capture(gl, snapshot, cam_id, *, depth=False):
    gl.update_scene(snapshot, camera=cam_id)
    params = calibration(gl, cam_id)
    if depth:
        gl.enable_depth_rendering()
    try:
        image = gl.render()
    finally:
        if depth:
            gl.disable_depth_rendering()
    if depth:
        eye = gl.scene.camera[0]
        image[(image <= eye.frustum_near) | (image >= eye.frustum_far*.99999)] = np.nan
    if params['mirrored']:
        image = image[:, ::-1].copy()
    return image, params


def backproject(depth, params, u, v, patch_radius=2):
    """Pure pinhole backprojection; no access to the simulation or object state."""
    h, w = depth.shape
    if not (0 <= u < w and 0 <= v < h and 0 <= patch_radius <= 16):
        raise ValueError('Pixel or radius out of range')
    r = patch_radius
    patch = depth[max(0, v-r):v+r+1, max(0, u-r):u+r+1]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if not valid.size:
        return dict(valid=False, xyz_mm=None, depth_m=None, height_above_table_mm=None)
    z = float(np.median(valid))
    optical = np.linalg.solve(params['K'], [u, v, 1.]) * z
    xyz = (np.asarray(params['T_world_cam'])[:3] @ np.r_[optical, 1.])*1000
    return dict(valid=True, xyz_mm=xyz.tolist(), depth_m=z, height_above_table_mm=float(xyz[2]))


def save_images(save_dir, images, overlay_grid, *, grid_camera=None):
    folder = Path(save_dir).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    cameras = {}
    for name, (rgb, params) in images.items():
        image = Image.fromarray(rgb)
        path = folder / f'{name}.png'
        image.save(path, compress_level=1)
        cameras[name] = dict(params, rgb_path=str(path))
        if overlay_grid and (grid_camera is None or name == grid_camera):
            draw = ImageDraw.Draw(image, 'RGBA')
            font = ImageFont.load_default(size=14)
            for x in range(0, 640, 80):
                draw.line((x, 0, x, 479), fill=(0, 230, 255, 145))
                draw.text((x+3, 4), f'u{x}', font=font, fill='white', stroke_width=2, stroke_fill='black')
            for y in range(0, 480, 80):
                draw.line((0, y, 639, y), fill=(0, 230, 255, 145))
                draw.text((3, y+20 if y == 0 else y+3), f'v{y}', font=font, fill='white',
                          stroke_width=2, stroke_fill='black')
            grid = folder / f'{name}_grid.png'
            image.save(grid, compress_level=1)
            cameras[name]['grid_path'] = str(grid)
    return cameras


class VisionError(ValueError):
    """Insufficient evidence; never substitute an assumed world pose."""

    def __init__(self, message, code='NO_GRASP'):
        super().__init__(message)
        self.code = code


def point_cloud(depth, params):
    """Organized world cloud in mm; signed fx already accounts for mirroring."""
    k, t = np.asarray(params['K']), np.asarray(params['T_world_cam'])
    v, u = np.ogrid[:depth.shape[0], :depth.shape[1]]
    rays = np.stack(((u-k[0, 2])*depth/k[0, 0], (v-k[1, 2])*depth/k[1, 1], depth), -1)
    return (rays @ t[:3, :3].T + t[:3, 3])*1000


@dataclass
class Segment:
    points: np.ndarray
    mask: np.ndarray
    support_mm: float
    rim_mm: float
    obstacles: np.ndarray


def _support(head, seed, table):
    """Vote for a local support in a metric annulus, not the global tabletop."""
    z = head[..., 2]
    dx, dy = head[..., 0]-seed[0], head[..., 1]-seed[1]
    radius2 = dx*dx + dy*dy
    low = (radius2 > 20**2) & (z >= table-2) & (z <= table+30)
    # Prefer the nearest sufficiently broad plane. The outer tabletop may
    # outvote a narrow tray's floor if we start with the full neighbourhood.
    for radius in (43, 70):
        window = low & (radius2 < radius**2)
        levels, counts = np.unique(np.rint(z[window]), return_counts=True)
        if not counts.size or counts.max() < 40:
            continue
        plane = window & (abs(z-levels[counts.argmax()]) < 1.2)
        if np.ptp(dx[plane]) >= 45 and np.ptp(dy[plane]) >= 45:
            level = float(np.median(z[plane]))
            return float(table) if abs(level-table) < 1 else level
    raise VisionError('目标周围没有足够可见的水平支撑面', 'SEGMENTATION_FAILED')


def segment(head, uv, *, side=None, table=0.):
    """Fuse calibrated clouds. Preserve pixel correspondence for release checks."""
    u, v = uv
    if not (0 <= u < head.shape[1] and 0 <= v < head.shape[0]):
        raise VisionError('目标像素超出头图范围', 'SEGMENTATION_FAILED')
    seed = head[v, u]
    if not np.isfinite(seed).all() or not 4 < seed[2]-table < 135:
        raise VisionError('目标像素不在可分离的物体上', 'SEGMENTATION_FAILED')
    support = _support(head, seed, table)
    if seed[2] <= support+3:
        raise VisionError('目标像素落在支撑面上，请点物体表面', 'SEGMENTATION_FAILED')
    surfaces = []
    for cloud in (head,) if side is None else (head, side):
        z = cloud[..., 2]
        mask = (z > support+3) & (z < table+140)
        for i in (0, 1):
            mask &= abs(cloud[..., i]-seed[i]) < 130
        if cloud is head:
            visible = mask
        surfaces.append(cloud[mask])
    points = np.concatenate(surfaces)
    origin = np.r_[seed[:2]-130, table]
    voxels = ((points-origin)/5).astype(int)
    volume = np.zeros((53, 53, 29), bool)
    volume[tuple(voxels.T)] = True
    labels, _ = ndimage.label(volume, np.ones((3, 3, 3)))
    component = labels[tuple(((seed-origin)/5).astype(int))]
    selected = labels[tuple(voxels.T)] == component
    image_mask = np.zeros_like(visible)
    image_mask[visible] = selected[:len(surfaces[0])]
    obj = points[selected]
    if len(obj) < 65 or image_mask.sum() < 25:
        raise VisionError('独立目标点数不足，请检查遮挡和选点', 'SEGMENTATION_FAILED')
    span = np.ptp(obj[:, :2], axis=0).max()
    if span > 125 or obj[:, 2].max() > table+136:
        raise VisionError(f'无法分离目标，连通区域宽 {span:.1f} mm，限宽 125 mm', 'SEGMENTATION_FAILED')
    obstacles = points[~selected]
    rim = support
    if support > table+1:
        # Only coherent, extended horizontal bands count as a container rim.
        levels, counts = np.unique(np.rint(obstacles[:, 2]), return_counts=True)
        for level in levels[counts >= 40]:
            band = obstacles[abs(obstacles[:, 2]-level) < 1.]
            span = np.ptp(band[:, :2], axis=0)
            if span.max() >= 110 or span.min() >= 65:
                rim = max(rim, float(level))
    return Segment(obj, image_mask, support, rim, obstacles)


def local_object(views, uv, destination=None, *, details=False):
    head = point_cloud(*views[0])
    target = segment(head, uv, side=point_cloud(*views[1]))
    drop = None
    if destination is not None:
        x, y = destination
        if not (0 <= x < head.shape[1] and 0 <= y < head.shape[0]):
            raise VisionError('落点超出头图范围', 'INVALID_DESTINATION')
        patch = head[max(0,y-2):y+3, max(0,x-2):x+3].reshape(-1, 3)
        if not np.isfinite(patch).all() or np.ptp(patch[:, 2]) > 4:
            raise VisionError('放置点深度不连续，请指定空旷的低平面', 'INVALID_DESTINATION')
        drop = np.median(patch, axis=0)
        if not -2 <= drop[2] <= 30 or np.linalg.norm(drop[:2]-head[uv[1], uv[0], :2]) < 60:
            raise VisionError('放置点不是独立的低平面', 'INVALID_DESTINATION')
    return (target if details else target.points), drop


def identify(rgb, target):
    """Small closed vocabulary for the bundled workcell; never consult scene IDs."""
    from scipy.ndimage import label

    def unique(mask, minimum):
        regions, count = label(mask)
        sizes = np.bincount(regions.ravel())[1:]
        if not count or sizes.max() < minimum or (sizes >= minimum).sum() != 1:
            raise VisionError('没有唯一且可见的目标或收纳盒，请改用新照片指定像素')
        y, x = np.where(regions == sizes.argmax()+1)
        return round(x.mean()), round(y.mean())

    r, g, b = rgb.astype(np.int16).transpose(2, 0, 1)
    if target == 'blue_mug':
        mask = (g-r > 25) & (b-r > 20) & (abs(g-b) < 27)
    elif target == 'orange_cube':
        mask = (r > 230) & (g < 130) & (b < 50)
    else:
        raise VisionError('不支持的视觉目标')
    floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
    return unique(mask, 150), unique(floor, 2500)
