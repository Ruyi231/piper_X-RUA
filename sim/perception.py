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


def capture(gl, snapshot, cam_id, *, depth=False, scene_option=None):
    gl.update_scene(snapshot, camera=cam_id, scene_option=scene_option)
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


def calibrated_depth(view, *, mask=None):
    """Require a rectified pinhole image in metres, not a raw device buffer.

    Reprojection uses all of K, whereas organized clouds use separable rays.
    Accept signed fx and off-centre crops but never silently discard skew.
    """
    if not isinstance(view, (tuple, list)) or len(view) != 2:
        raise VisionError('缺少同步深度及标定', 'SENSOR_ERROR')
    depth, p = view
    if (not isinstance(depth, np.ndarray) or depth.ndim != 2 or depth.dtype.kind != 'f'
            or not depth.size or not isinstance(p, dict)):
        raise VisionError('深度应为以米为单位的二维浮点图', 'SENSOR_ERROR')
    try:
        k, t = np.asarray(p.get('K')), np.asarray(p.get('T_world_cam'))
    except (TypeError, ValueError) as exc:
        raise VisionError('相机标定矩阵格式错误', 'SENSOR_ERROR') from exc
    for key, expected in zip(('height', 'width'), depth.shape):
        value = p.get(key, expected)
        if not isinstance(value, (int, np.integer)) or isinstance(value, bool) or value != expected:
            raise VisionError('标定图像尺寸与深度不一致', 'SENSOR_ERROR')
    if (k.shape != (3, 3) or k.dtype.kind not in 'iuf' or not np.isfinite(k).all()
            or abs(k[0, 0]) < 1 or k[1, 1] < 1 or k[0, 1] != 0 or k[1, 0] != 0
            or not np.array_equal(k[2], [0, 0, 1])
            or not isinstance(p.get('mirrored', False), (bool, np.bool_))
            or p.get('mirrored', k[0, 0] < 0) != (k[0, 0] < 0)):
        raise VisionError('镜像或针孔内参与图像不一致', 'SENSOR_ERROR')
    if (t.shape != (4, 4) or t.dtype.kind not in 'iuf' or not np.isfinite(t).all()
            or not np.array_equal(t[3], [0, 0, 0, 1])):
        raise VisionError('相机外参格式错误', 'SENSOR_ERROR')
    rotation = t[:3, :3].astype(float)
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5, rtol=0)
            or np.linalg.det(rotation) <= 0):
        raise VisionError('相机外参不是右手刚体变换', 'SENSOR_ERROR')
    masks = p.get('arm_depth_by_side', {})
    if not isinstance(masks, dict):
        raise VisionError('分臂深度掩码格式错误', 'SENSOR_ERROR')
    fields = {'robot_depth_m', 'arm_depth_m'}.intersection(p)
    if mask:
        fields.add(mask)
    for projection in [*masks.values(), *(p.get(key) for key in fields)]:
        if (not isinstance(projection, np.ndarray) or projection.dtype.kind != 'f'
                or projection.shape != depth.shape):
            raise VisionError('缺少与深度同步的机械臂投影', 'SENSOR_ERROR')
    return depth, p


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


# Conservative limits for a 100 mm parallel jaw, independent of scene assets.
MAX_SUPPORT = 100.
MAX_HEIGHT = 210.
MAX_SPAN = 160.


def _support(head, seed, table):
    """Vote for a local support in a metric annulus, not the global tabletop."""
    z = head[..., 2]
    dx, dy = head[..., 0]-seed[0], head[..., 1]-seed[1]
    radius2 = dx*dx + dy*dy
    low = (radius2 > 20**2) & (z >= table-2) & (z <= min(table+MAX_SUPPORT, seed[2]-3))
    # Prefer the nearest sufficiently broad plane. The outer tabletop may
    # outvote a narrow tray's floor if we start with the full neighbourhood.
    for radius in (43, 70, 100):
        window = low & (radius2 < radius**2)
        levels, counts = np.unique(np.rint(z[window]), return_counts=True)
        if not counts.size or counts.max() < 40:
            continue
        plane = window & (abs(z-levels[counts.argmax()]) < 1.2)
        # Do not accept the top face of the object being segmented as its floor.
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
    if not np.isfinite(seed).all() or not 4 < seed[2]-table < MAX_HEIGHT:
        raise VisionError('目标像素不在可分离的物体上', 'SEGMENTATION_FAILED')
    support = _support(head, seed, table)
    if seed[2] <= support+3:
        raise VisionError('目标像素落在支撑面上，请点物体表面', 'SEGMENTATION_FAILED')
    surfaces = []
    # Never crop a large merged component down to the accepted span.
    extent = MAX_SPAN+10
    pitch = 5.
    for cloud in (head,) if side is None else (head, side):
        z = cloud[..., 2]
        mask = (z > support+3) & (z < table+MAX_HEIGHT+pitch)
        for i in (0, 1):
            mask &= abs(cloud[..., i]-seed[i]) < extent
        if cloud is head:
            visible = mask
        surfaces.append(cloud[mask])
    points = np.concatenate(surfaces)
    origin = np.r_[seed[:2]-extent, table]
    voxels = ((points-origin)/pitch).astype(int)
    n = int(2*extent/pitch)+1
    volume = np.zeros((n, n, int(MAX_HEIGHT/pitch)+2), bool)
    volume[tuple(voxels.T)] = True
    labels, _ = ndimage.label(volume, np.ones((3, 3, 3)))
    component = labels[tuple(((seed-origin)/pitch).astype(int))]
    selected = labels[tuple(voxels.T)] == component
    image_mask = np.zeros_like(visible)
    image_mask[visible] = selected[:len(surfaces[0])]
    obj = points[selected]
    if len(obj) < 65 or image_mask.sum() < 25:
        raise VisionError('独立目标点数不足，请检查遮挡和选点', 'SEGMENTATION_FAILED')
    if obj[:, 2].max()-support < 10 and np.ptp(obj[:, :2], axis=0).min() > 100:
        raise VisionError('选中的是大面积低平面，并非可分离的抓取物', 'SEGMENTATION_FAILED')
    span = np.ptp(obj[:, :2], axis=0).max()
    if span > MAX_SPAN or obj[:, 2].max() > table+MAX_HEIGHT:
        raise VisionError(f'无法分离目标，连通区域宽 {span:.1f} mm，限宽 {MAX_SPAN:g} mm', 'SEGMENTATION_FAILED')
    obstacles = points[~selected]
    rim = support
    if support > table+1:
        # Only coherent, extended horizontal bands count as a container rim.
        levels, counts = np.unique(np.rint(obstacles[:, 2]), return_counts=True)
        for level in levels[counts >= 40]:
            band = obstacles[abs(obstacles[:, 2]-level) < 1.]
            delta = band[:, :2]-seed[:2]
            span = np.ptp(delta, axis=0)
            # A raised arm or neighbouring object is not a rim. Require
            # evidence around the seed, not just a wide horizontal stripe.
            angles = np.arctan2(delta[:, 1], delta[:, 0])
            sectors = np.histogram(angles, 12, (-np.pi, np.pi))[0]
            if span.min() >= 65 and np.count_nonzero(sectors >= 2) >= 7:
                rim = max(rim, float(level))
    return Segment(obj, image_mask, support, rim, obstacles)


MAX_CLOUD_POINTS = 4096


def _cloud_indices(points):
    """Bound only the wire payload. Retain extrema, even on a one-pixel rim."""
    if len(points) <= MAX_CLOUD_POINTS:
        return slice(None)
    extrema = np.unique(np.r_[points.argmin(axis=0), points.argmax(axis=0)])
    remaining = np.ones(len(points), dtype=bool)
    remaining[extrema] = False
    other = np.flatnonzero(remaining)
    # Deterministic strata over valid pixels, not a crop of the top-left corner.
    count = MAX_CLOUD_POINTS-len(extrema)
    picks = ((np.arange(count)+.5)*len(other)/count).astype(int)
    return np.sort(np.r_[extrema, other[picks]])


def region(depth, camera, req, *, include_points):
    """Measure the requested grid before limiting returned points (at most 640×480)."""
    (x, y), (u, v) = req.roi
    patch = depth[y:v+1:req.stride, x:u+1:req.stride]
    # Shift and scale the intrinsics for this exact sampling lattice, including
    # the negative head-camera focal length. Avoid full-image ray/UV matrices.
    k = np.array(camera['K'], dtype=float)
    k[:2, 2] -= [x, y]
    k[:2] /= req.stride
    with np.errstate(invalid='ignore'):  # infinite depth is a missing return
        xyz = point_cloud(patch, dict(camera, K=k))
    raw = np.isfinite(xyz).all(axis=2) & (patch > 0)
    valid = raw
    if req.z_range_mm:
        lo, hi = req.z_range_mm
        valid = raw & (xyz[..., 2] >= lo) & (xyz[..., 2] <= hi)
    points = xyz[valid]
    out = dict(frame_id=req.frame_id, cam_id=req.cam_id, stride=req.stride,
               count=len(points), valid_count=len(points), downsampled=False)
    if not len(points):
        if raw.any():
            z = xyz[..., 2][raw]
            return dict(out, code='EMPTY_SELECTION', raw_valid_count=len(z),
                        raw_z_range_mm=[float(z.min()), float(z.max())],
                        message='Z 筛选后选区为空，可在同一帧调整或取消 z_range_mm 后重试')
        if np.any(np.isfinite(depth) & (depth > 0)):
            return dict(out, code='INSUFFICIENT_POINTS',
                        message='选区采样点没有有效深度，可在同一帧调整选区或减小步长')
        return dict(out, code='SENSOR_ERROR', message='整帧没有有效深度')
    low, high = points.min(axis=0), points.max(axis=0)
    out.update(min_mm=low.tolist(), max_mm=high.tolist(), span_mm=(high-low).tolist(),
               median_mm=np.median(points, axis=0).tolist())
    if include_points:
        keep = _cloud_indices(points)
        samples = points[keep]
        rows, cols = np.divmod(np.flatnonzero(valid)[keep], patch.shape[1])
        uv = np.column_stack((x+cols*req.stride, y+rows*req.stride))
        out.update(count=len(samples), downsampled=len(samples) < len(points),
                   uv=uv.tolist(), xyz_mm=samples.round(3).tolist())
    return out


class ClearanceError(VisionError):
    def __init__(self, message, **detail):
        super().__init__(message, 'GRIPPER_CLEARANCE')
        self.detail = detail


def masked_cloud(depth, camera):
    """Exclude only measured arm returns, keeping registration images intact."""
    valid = np.isfinite(depth) & (depth > 0)
    arm_depth = camera.get('arm_depth_m')
    if arm_depth is None:
        return point_cloud(np.where(valid, depth, np.nan), camera), 0
    with np.errstate(invalid='ignore'):
        own = valid & np.isfinite(arm_depth) & (arm_depth > 0) & (np.abs(depth-arm_depth) <= .0005)
    return point_cloud(np.where(valid & ~own, depth, np.nan), camera), int(own.sum())


def grasp_cloud(views):
    """Unproject once per batch. Keep origin view and pixel for diagnostics."""
    clouds = []
    excluded = 0
    for depth, camera in views[:2]:
        cloud, count = masked_cloud(depth, camera)
        excluded += count
        clouds.append(cloud.reshape(-1, 3))
    wrists = views[0][1].get('wrist_points_mm')
    if wrists is not None:
        clouds.append(wrists)
    return np.vstack(clouds), excluded


def _depth_speck(views, index, point):
    # Only discard a single isolated depth glitch contradicted by a second
    # camera looking through the same location. Silhouettes stay obstacles.
    if len(views) < 2:
        return False
    first = views[0][0].size
    if index >= first + views[1][0].size:
        return False
    source = int(index >= first)
    image = views[source][0]
    y, x = divmod(index-source*first, image.shape[1])
    block = image[y-1:y+2, x-1:x+2]
    if block.size != 9:
        return False
    ring = np.delete(block.ravel(), 4)
    if not (np.isfinite(ring).all() and np.ptp(ring) < .003 and np.min(abs(ring-image[y,x])) > .008):
        return False
    depth, camera = views[1-source]
    t = np.asarray(camera['T_world_cam'])
    xyz = (point/1000 - t[:3,3]) @ t[:3,:3]
    if xyz[2] <= 0:
        return False
    u, v = np.rint((np.asarray(camera['K']) @ xyz)[:2]/xyz[2]).astype(int)
    patch = depth[v-1:v+2, u-1:u+2]
    return (1 <= u < depth.shape[1]-1 and 1 <= v < depth.shape[0]-1 and
            np.isfinite(patch).all() and np.all(patch > xyz[2]+.01))


def spatial_samples(points_mm, pitch=1.5):
    """One measured point per occupied cell, for positive evidence only.

    Anchor at the measured patch, not the world origin. Replaying a frame or
    changing the camera order must not turn one pixel into multiple supports.
    Keep raw returns in all obstacle checks.
    """
    if not len(points_mm):
        return points_mm
    cells = np.floor((points_mm-points_mm.min(0))/pitch).astype(np.int64)
    keys = np.ravel_multi_index(cells.T, cells.max(0)+1)
    return points_mm[np.unique(keys, return_index=True)[1]]


def _visible_sample_count(views, indices, local):
    """Count observed support, not contact or a measured grasp width.

    A coarse fusion voxel can contain several genuinely distinct rays of a
    close view. In that case require one *single* calibrated image to resolve
    a patch, never pooling repeats from other views or unorganized points.
    """
    count = len(spatial_samples(local))
    if count >= 6 or len(local) < 6:
        return count
    offset = 0
    for depth, params in views[:2]:
        if depth is None:
            break
        pixels = indices-offset
        mask = (pixels >= 0) & (pixels < depth.size)
        offset += depth.size
        if mask.sum() < 6:
            continue
        rays = pixels[mask]
        v, u = np.divmod(rays, depth.shape[1])
        # A line of pixels or a speck provides no two-dimensional patch.
        if min(np.ptp(u), np.ptp(v)) < 2 or np.linalg.matrix_rank(
                np.column_stack((u-u.mean(), v-v.mean()))) < 2:
            continue
        k = np.asarray(params['K'])
        pitch = np.median(depth[v, u])*1000/min(abs(k[0, 0]), abs(k[1, 1]))
        if not 0 < pitch < 1.5:
            continue
        cells = spatial_samples(local[mask], pitch=max(.75, pitch))
        if len(cells) >= 6:
            count = max(count, len(cells))
    return count


def evaluate_grasp(views, xyz_mm, rotation, opening_mm, expected_width_mm=None, *, cloud=None):
    """Check the visible closing corridor, not an inferred connected component."""
    points, excluded = grasp_cloud(views) if cloud is None else cloud
    nearby = np.flatnonzero((np.abs(points-xyz_mm) < 160).all(axis=1))
    x, y, z = ((points[nearby]-xyz_mm) @ rotation.as_matrix()).T
    a, b = np.abs(x), np.abs(y)
    # This estimate only sizes the optical and nominal FK envelopes. Local
    # +/-Y are symmetric about the proposed TCP, not about the sample mean.
    inferred = expected_width_mm is None
    if inferred:
        corridor = (a <= 12) & (b < opening_mm/2) & (z >= -10) & (z <= 55)
        band = corridor & (z <= 10)
        section = spatial_samples(np.column_stack((x[band], y[band], z[band])))
        if len(section) < 6:
            section = spatial_samples(np.column_stack((x[corridor], y[corridor], z[corridor])))
        if len(section) < 6:
            raise VisionError('对夹区缺少可见表面证据', 'NO_GRASP')
        expected_width_mm = max(2., 2*float(np.percentile(abs(section[:, 1]), 98)))
    if opening_mm < expected_width_mm+2:
        raise ClearanceError('预张开度不足，至少保留 2 mm 余量', part='opening',
                             minimum_opening_mm=expected_width_mm+2)
    outer, inner = opening_mm/2, expected_width_mm/2
    pad = (a < 13) & (abs(z) < 11) & (b > outer-1) & (b < outer+9)
    shank = (a < 20) & (z > 10) & (z < 67) & (b > inner+1) & (b < outer+23)
    palm = (a < 30) & (b < 45) & (z > 58) & (z < 125)
    for part, name, mask in [('pad', '指垫', pad), ('shank', '指杆', shank), ('palm', '掌部', palm)]:
        if mask.any():
            ids = nearby[mask]
            if len(ids) == 1 and _depth_speck(views, ids[0], points[ids[0]]):
                continue
            hits = np.column_stack((x[mask], y[mask], z[mask]))
            hint = '' if 'arm_depth_m' in views[0][1] else '；请用 --arm left/right 指定待评估手臂'
            raise ClearanceError(f'{name}与可见表面净空不足（{len(ids)} 个采样点）'+hint,
                                 part=part, samples=len(ids), xyz_mm=points[ids].mean(0).round(2).tolist(),
                                 tcp_bounds_mm=np.array([hits.min(0), hits.max(0)]).round(2).tolist())
    # A top surface just above the pads is useful evidence when one side is occluded.
    inside = (a <= 12) & (b <= inner+3) & (z >= -10) & (z <= 55)
    local = np.column_stack((x[inside], y[inside], z[inside]))
    visible = _visible_sample_count(views, nearby[inside], local)
    if visible < 6:
        raise VisionError('对夹区缺少可见表面证据', 'NO_GRASP')
    return dict(xyz_mm=list(xyz_mm), rpy_deg=rotation.as_euler('xyz', degrees=True).tolist(),
                width_mm=expected_width_mm, width_source='rgbd' if inferred else 'hint',
                opening_mm=opening_mm, visible_samples=visible,
                excluded_arm_samples=excluded,
                visible_y_span_mm=float(np.ptp(y[inside])))
