"""Opt-in aliases for old pick-place clients. Pixel skills never consult these."""
import numpy as np

from .perception import VisionError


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


def validate(expected, segment, ring):
    points, support = segment.points, segment.support_mm
    top = np.percentile(points[:, 2], 99.5)
    if expected == 'blue_mug' and ring is None:
        raise VisionError('蓝绿色区域没有可识别的杯沿')
    if expected == 'orange_cube':
        span = np.ptp(points[:, :2], axis=0)
        if not 35 < top-support < 45 or not np.all((span > 35) & (span < 60)) or ring:
            raise VisionError('橙色区域不符合积木尺寸')
