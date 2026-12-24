"""Conservative placement evidence from two registered head RGB-D observations."""
import numpy as np
from scipy import ndimage

from .perception import MAX_HEIGHT, MAX_SPAN, MAX_SUPPORT, VisionError, point_cloud, segment


def _head(views):
    depth, params = views[0]
    rgb, rgb_params = views[-1]
    if depth.ndim != 2 or rgb.shape != (*depth.shape, 3):
        raise VisionError('缺少同步头图 RGB，请用 skill_views(None) 采集前后帧')
    if not _aligned(params, rgb_params):
        raise VisionError('头图颜色与深度未对齐')
    return depth, rgb, params


def _aligned(a, b):
    return all(np.allclose(a[key], b[key], atol=1e-6, rtol=0) for key in ('K', 'T_world_cam'))


def _level(z):
    # Dominant horizontal support in millimetres, not an assumed table pose.
    values, counts = np.unique(np.rint(z), return_counts=True)
    if not counts.size or counts.max() < 20:
        raise VisionError('无法从深度确认支撑平面')
    return values[counts.argmax()]


def _appearance(pixels):
    # Separate chromaticity from intensity so a change of shadow is tolerable,
    # but dark and light achromatic surfaces do not become indistinguishable.
    rgb = pixels.astype(float)
    brightness = rgb.mean(axis=1, keepdims=True)
    return np.column_stack((rgb / np.maximum(3 * brightness, 1), brightness / 900))


def _shape(mask, depth):
    # Principal image widths distinguish an elongated finger from a compact
    # object of the same area. Range correct both widths and projected area.
    variance = np.linalg.eigvalsh(np.cov(np.nonzero(mask)))
    widths = np.sqrt(np.maximum(variance, 0)) * np.median(depth[mask])
    return np.square(depth[mask]).sum(), widths


def _verify(before, after, target_uv, destination_uv, info, loaded):
    d0, rgb0, params = _head(before)
    d1, rgb1, current = _head(after)
    if d0.shape != d1.shape or not _aligned(params, current):
        raise VisionError('前后头图视角或尺寸不一致')
    for u, v in (target_uv, destination_uv):
        if not (0 <= u < d0.shape[1] and 0 <= v < d0.shape[0]):
            raise VisionError('目标或落点超出头图范围')
    u, v = target_uv
    x, y = destination_uv
    valid0 = np.isfinite(d0) & (d0 > 0)
    valid = valid0 & np.isfinite(d1) & (d1 > 0)
    if not valid0[v, u] or not valid0[y, x]:
        raise VisionError('原目标或落点深度无效')

    p0 = point_cloud(d0, params)
    p1 = point_cloud(d1, current)
    z0, z1 = p0[..., 2], p1[..., 2]
    table = _level(z0[valid0])
    # Use the pre-action local support and 3-D component, not the entire
    # 2-D silhouette of a container connected to its raised floor.
    obj = segment(p0, target_uv, table=table)
    source = obj.mask
    support = obj.support_mm
    # An overhead ray can hit a hollow object's inner floor, disconnected
    # from the lip in depth. Include only an enclosing, same-colour lip for
    # visual comparison. Never use this silhouette for finger placement.
    if z0[source].max() <= support + 10:
        raised = valid0 & (z0 > support + 10) & (z0 < table + MAX_HEIGHT)
        color = np.median(_appearance(rgb0[source]), axis=0)
        raised[raised] = np.linalg.norm(_appearance(rgb0[raised]) - color, axis=1) < .10
        if ndimage.binary_fill_holes(raised)[v, u]:
            labels, _ = ndimage.label(source | raised)
            outline = labels == labels[v, u]
            if np.ptp(p0[outline, :2], axis=0).max() <= MAX_SPAN:
                source = outline
    info['source_support_mm'] = round(support, 2)
    height = np.percentile(z0[source], 98) - support
    exposed = valid & (d1 > d0 + .003) & (abs(z1 - support) <= 3)
    removed = exposed[source].mean()
    info.update(source_pixels=int(source.sum()), removed_fraction=round(float(removed), 3))
    if removed < .70:
        raise VisionError('原目标未充分移走，或原位置被遮挡')

    drop = p0[y, x]
    if np.linalg.norm(drop[:2] - p0[v, u, :2]) < 60:
        raise VisionError('落点与原目标过近')
    distance = np.hypot(p0[..., 0] - drop[0], p0[..., 1] - drop[1])
    # Estimate the low support around the click even if part of the box is
    # occupied. Compare only rays that previously saw that support, not a cup,
    # a wall or a passing arm. Keep components whole until after size checks.
    low = valid0 & (distance < 75) & (abs(z0 - table) <= MAX_SUPPORT)
    floor = _level(z0[low])
    # Prefer the selected floor near an edge where the outside table dominates.
    if low[y, x] and np.count_nonzero(low & (abs(z0 - drop[2]) < 2)) > low.sum() * .20:
        floor = drop[2]
    raised = valid & (d0 > d1 + .003) & (abs(z0 - floor) <= 3) & (z1 > floor + 3)
    regions, _ = ndimage.label(raised)
    area, widths = _shape(source, d0)
    if widths.min() < 1e-6:
        raise VisionError('原目标轮廓过窄，无法比较尺寸')
    reference = np.percentile(_appearance(rgb0[source]), [25, 50, 75], axis=0)
    # A same-looking item sliding across the box exposes its old footprint.
    lost = (valid & ~source & (distance < 110) & (z0 > floor + 3) & (z0 < floor + MAX_HEIGHT)
            & (d1 > d0 + .003) & (abs(z1 - floor) <= 3))
    similar = np.linalg.norm(_appearance(rgb0[lost]) - reference[1], axis=1) < .11
    lost_area = np.square(d0[lost][similar]).sum()
    info['candidates'] = []
    sizes = np.bincount(regions.ravel())
    for index in np.flatnonzero(sizes[1:] >= 20) + 1:
        patch = regions == index
        center = np.median(p1[patch, :2], axis=0)
        offset = np.linalg.norm(center - drop[:2])
        if offset > 70:
            continue
        top = np.percentile(z1[patch], 98) - floor
        added, new_widths = _shape(patch, d1)
        scale = new_widths / widths
        colors = np.percentile(_appearance(rgb1[patch]), [25, 50, 75], axis=0)
        error = np.linalg.norm(colors - reference, axis=1).mean()
        info['candidates'].append(dict(offset_mm=round(float(offset), 1),
                                       height_ratio=round(float(top / height), 2),
                                       area_ratio=round(float(added / area), 2),
                                       net_ratio=round(float((added - lost_area) / area), 2),
                                       width_ratios=scale.round(2).tolist(),
                                       color_error=round(float(error), 3)))
        if not (top <= MAX_HEIGHT and .45 <= top / height <= 1.65 and .35 <= added / area <= 2.2
                and np.all((scale >= .4) & (scale <= 1.9))
                and added - lost_area >= .30 * area and error < .10):
            continue
        if loaded:
            # A container alone at the destination is not sufficient evidence.
            # Compare the colour and height of the upper part independently.
            upper0 = source & (z0 > support + .72*height)
            upper1 = patch & (z1 > floor + .72*height)
            if upper0.sum() < 12 or upper1.sum() < max(12, .3*upper0.sum()):
                continue
            shade = np.median(_appearance(rgb0[upper0]), axis=0)
            if np.linalg.norm(shade-np.median(_appearance(rgb1[upper1]), axis=0)) > .1:
                continue
        # Do not certify a small exposed part of a connected, higher arm.
        border = ndimage.binary_dilation(patch) & ~patch
        if np.any(valid & border & (d0 > d1 + .003) & (z1 > floor + 1.8 * height)):
            continue
        return
    raise VisionError('落点附近未发现颜色、尺寸和高度均与原目标相符的新增物体')


def verify(before, after, target_uv, destination_uv, *, loaded=False) -> dict:
    """Check visible relocation, not contact, grasp release or physical stability."""
    info = {}
    try:
        _verify(before, after, target_uv, destination_uv, info, loaded)
    except VisionError as exc:
        return dict(confirmed=False, reason=str(exc), **info)
    except (TypeError, IndexError, KeyError, AttributeError, ValueError):
        return dict(confirmed=False, reason='头图数据或像素参数不完整', **info)
    return dict(confirmed=True, reason='原位置已露出支撑面，落点附近新增物体与原目标相符', **info)
