"""Registration of a user's RGB-D click. No robot, scene IDs or object metadata."""
import numpy as np

from .perception import VisionError, calibrated_depth


def _stale(reason):
    raise VisionError(reason + '，请重新拍照', 'STALE_FRAME')


def depth_changes(a, b, *, require_overlap=False):
    """A zero/negative device sample is a lost ray just like NaN or infinity."""
    va, vb = np.isfinite(a) & (a > 0), np.isfinite(b) & (b > 0)
    shared = va & vb
    if require_overlap:
        if not va.any():
            raise VisionError('固定相机无有效深度', 'SENSOR_ERROR')
        if not shared.any():
            _stale('当前图像与参考图像缺少共同深度')
    with np.errstate(invalid='ignore'):
        return (va != vb) | (shared & (abs(a-b) > .005))


def register(views, uv, *, destination=False):
    """One bounded image-space correction before planning; never move a drop click.

    views: current head, side, frozen head depth, frozen RGB, current RGB.
    The small patch protects the actual click, the large patch supplies context.
    A depth discontinuity moving one pixel is not a 50 mm object translation.
    """
    new, camera = views[0]
    old, frozen = views[2]
    label = '落点' if destination else '目标'
    if old.shape != new.shape or any(not np.allclose(camera[k], frozen[k], atol=1e-6, rtol=0)
                                     for k in ('K', 'T_world_cam')):
        _stale('头图标定已变化')
    u, v = uv
    r = min(16, u-3, v-3, new.shape[1]-4-u, new.shape[0]-4-v)
    if r < 6 or not np.isfinite(old[v, u]) or old[v, u] <= 0:
        _stale(label+'缺少有效深度')
    old_rgb, new_rgb = views[3][0], views[4][0]
    reference = old[v-r:v+r+1, u-r:u+r+1]
    colour = old_rgb[v-5:v+6, u-5:u+6].astype(float)
    matches = []
    # Limit both pixel displacement and world displacement, including mirrored cameras.
    f = min(abs(camera['K'][i][i]) for i in (0, 1))
    for dx, dy in sorted(((i, j) for i in range(-3, 4) for j in range(-3, 4)),
                         key=lambda d: d[0]**2+d[1]**2):
        distance = np.hypot(dx, dy)
        if distance > 3 or distance*old[v, u] > .006*f or (distance and destination):
            continue
        x, y = u+dx, v+dy
        patch = new[y-r:y+r+1, x-r:x+r+1]
        delta = np.abs(patch-reference)
        good = np.isfinite(delta) & (delta <= .005) & (patch > 0) & (reference > 0)
        if not good[r, r]:
            continue
        local = good[r-5:r+6, r-5:r+6]
        if local.mean() < .85 or good.mean() < .86:
            continue
        error = np.abs(new_rgb[y-5:y+6, x-5:x+6] - colour).max(axis=-1)
        same = (error < 48) & local
        if not same[5, 5] or same.mean() < .78:
            continue
        score = good.mean() + same.mean() - .005*distance
        if not distance and local.mean() >= .96 and good.mean() >= .97 and same.mean() >= .93:
            return uv
        matches.append((score, x, y))
    if not matches:
        _stale(label+'局部深度或外观不一致')
    score, x, y = max(matches)
    if any(score-s < .025 and np.hypot(x-i, y-j) > 2 for s, i, j in matches):
        _stale(label+'存在多个匹配位置')
    return x, y


def changed(previous, latest, target, destination):
    """Compare planned vs. live pixels immediately before committing PD motion."""
    if latest is None:
        _stale('预检期间照片已失效')
    pair = [latest[0], latest[1], previous[0], previous[-1], latest[-1]]
    corrected = register(pair, target)
    if destination is not None:
        register(pair, destination, destination=True)
    if corrected != target:
        return True
    # A new obstacle can leave the centre pixel unchanged. Check a wider
    # context before trusting the already-planned clearance and footprint.
    for u, v in (target, destination) if destination is not None else (target,):
        area = np.s_[max(0,v-36):v+37, max(0,u-36):u+37]
        a, b = previous[0][0][area], latest[0][0][area]
        if np.count_nonzero(depth_changes(a, b)) > 40:
            return True
    return False


def validate_program(views):
    """A world-space program cannot follow a shifted pixel. Never warp its waypoints."""
    if not views:
        _stale('程序引用的照片已失效')
    if len(views) < 6:
        raise VisionError('缺少完整的当前图像和参考图像', 'SENSOR_ERROR')
    for fresh, frozen in ((views[0], views[2]), (views[1], views[5])):
        a, camera = calibrated_depth(fresh)
        b, reference = calibrated_depth(frozen)
        if a.shape != b.shape:
            raise VisionError('当前与参考深度尺寸不匹配', 'SENSOR_ERROR')
        if any(not np.allclose(camera[k], reference[k], atol=1e-6, rtol=0)
               for k in ('K', 'T_world_cam')):
            _stale('相机标定已变化')
        diff = depth_changes(a, b, require_overlap=True)
        if fresh is views[0]:
            for rgb in views[3:5]:
                if (not isinstance(rgb, (tuple, list)) or not rgb or not isinstance(rgb[0], np.ndarray)
                        or rgb[0].shape != (*a.shape, 3) or rgb[0].dtype != np.uint8):
                    raise VisionError('头部彩色图与深度未对齐', 'SENSOR_ERROR')
            diff |= np.max(abs(views[3][0].astype(np.int16)-views[4][0]), axis=2) > 48
        # Reject coherent 4×4 patches; tolerate isolated silhouette jitter.
        if diff.any():
            from scipy.ndimage import uniform_filter
            if uniform_filter(diff.astype(np.float32), size=4).max() >= .75:
                _stale('程序规划所用场景已变化')
