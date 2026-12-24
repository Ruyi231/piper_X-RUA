"""Tabletop parallel-jaw proposals from observed surfaces only (mm, degrees)."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from .perception import VisionError


@dataclass
class Candidate:
    part: str
    center: np.ndarray
    xyz: np.ndarray
    rotation: Rotation
    width: float
    score: float
    height: float
    support_mm: float = 0.
    rim_mm: float = 0.

    @property
    def rpy(self):
        return self.rotation.as_euler('xyz', degrees=True)

    @property
    def approach(self):
        return -self.rotation.as_matrix()[:, 2]

    def describe(self):
        return dict(part=self.part, support_mm=self.support_mm, rim_mm=self.rim_mm,
                    xyz_mm=self.xyz.tolist(), rpy_deg=self.rpy.tolist(),
                    approach=self.approach.tolist(), width_mm=self.width,
                    opening_mm=min(100., self.width+22), score=self.score)


def _mug(points, top):
    # Fit a horizontal rim, not the entire contour (a handle biases its centroid).
    rim = points[points[:, 2] > top-2.5, :2]
    if len(rim) < 40:
        return None
    fit = np.c_[2*rim, np.ones(len(rim))]
    center = np.linalg.lstsq(fit, (rim**2).sum(1), rcond=None)[0][:2]
    radii = np.linalg.norm(rim-center, axis=1)
    inner, outer = np.percentile(radii, [10, 95])
    angles = np.arctan2(rim[:, 1]-center[1], rim[:, 0]-center[0])
    if not 14 < outer < 46 or outer-inner > 5 or np.count_nonzero(np.histogram(angles, 12, (-np.pi, np.pi))[0]) < 9:
        return None
    radial = np.linalg.norm(points[:, :2]-center, axis=1)
    handle = points[radial > outer+4]
    return center, outer, handle


def _directions(xy):
    # PCA supplies object axes; the minimum-area rectangle is less sensitive
    # to the two cameras sampling opposite faces at different densities.
    _, axes = np.linalg.eigh(np.cov(xy.T))
    angles = np.arange(0., 90., 2.)
    basis = np.array([np.cos(np.deg2rad(angles)), np.sin(np.deg2rad(angles))])
    span = np.ptp(xy @ basis, axis=0)*np.ptp(xy @ np.vstack((-basis[1], basis[0])), axis=0)
    best = angles[span.argmin()]
    return [best, best+90, np.rad2deg(np.arctan2(*axes[::-1, 1])), 0., 45., -45.]


def _support(xy, normal):
    """PCA normals on the two support strips; reject isolated point contacts."""
    depth = xy @ normal
    lo, hi = np.percentile(depth, [.4, 99.6])
    quality = []
    for edge in (lo, hi):
        strip = xy[abs(depth-edge) < 2.5]
        if len(strip) < 4:
            return 0., 0.
        values, axes = np.linalg.eigh(np.cov(strip.T))
        quality.append(abs(axes[:, 0] @ normal)*min(1., np.sqrt(max(0., values[1]))/4))
    return hi-lo, min(quality)


def candidates(points, part='auto', strategy='auto', expected=None, *, segment=None):
    support = segment.support_mm if segment else 0.
    rim = segment.rim_mm if segment else 0.
    top = np.percentile(points[:, 2], 99.5)
    mug = _mug(points, top)
    if expected == 'blue_mug' and mug is None:
        raise VisionError('蓝绿色区域没有可识别的杯沿')
    if expected == 'orange_cube':
        span = np.ptp(points[:, :2], axis=0)
        if not 35 < top-support < 45 or not np.all((span > 35) & (span < 60)) or mug:
            raise VisionError('橙色区域不符合积木尺寸')
    if part == 'handle' and mug is None:
        raise VisionError('未识别到连续杯沿，不能确认杯把')
    if mug:
        center, radius, handle = mug
        shape = points[np.linalg.norm(points[:, :2]-center, axis=1) < radius+1]
    else:
        shape = points
    xy = shape[:, :2]
    height = support + max(15., (top-support)*.52)
    angles = _directions(xy)
    if part == 'handle':
        if len(handle) < 25 or np.ptp(handle[:, 2]) < 12:
            raise VisionError('杯把点云不完整')
        delta = handle[:, :2]-center
        outward = np.mean(delta, axis=0)
        if np.linalg.norm(outward) < radius:
            raise VisionError('无法分离单侧杯把')
        outward /= np.linalg.norm(outward)
        reach = delta @ outward
        end = np.percentile(reach, 98)
        if end-radius < 15 or reach.min() < radius-3 or np.ptp(delta @ np.array([-outward[1], outward[0]])) > 24:
            raise VisionError('杯把与杯身之间没有可靠的指垫净空')
        tip = handle[reach > end-7]
        height = np.median(tip[:, 2])
        xy = tip[:, :2]
        angles = [np.rad2deg(np.arctan2(outward[1], outward[0]))]
    proposals = []
    seen = []
    for yaw in angles:
        yaw = (yaw+90)%180-90 if part != 'handle' else yaw
        if any(abs((yaw-a+90)%180-90) < 4 for a in seen):
            continue
        seen.append(yaw)
        basis = Rotation.from_euler('z', yaw, degrees=True).as_matrix()[:2, :2]
        local = xy @ basis
        middle = (np.percentile(local, .3, axis=0)+np.percentile(local, 99.7, axis=0))/2
        target = middle @ basis.T
        if mug and part != 'handle':
            target = center
        width, opposition = _support(xy, basis[:, 1])
        if not 6 <= width <= 86 or opposition < .25:
            continue
        if part == 'handle':
            tilts = [25, 15, 10, 40, 0, 70]
        else:
            tilts = [0, 22, -22, 40, -40, 70, -70]
        for tilt in tilts:
            kind = 'top' if not tilt else 'side' if abs(tilt) >= 65 else 'tilted'
            if strategy not in ('auto', kind):
                continue
            rot = Rotation.from_euler('xyz', [0, tilt, yaw], degrees=True)
            origin = np.r_[target, height]
            # TCP closes along local Y. Reject sweeps where an open pad or
            # the wider finger shank would hit the body before closing.
            local_cloud = (points-origin) @ rot.as_matrix()
            x, y, z = local_cloud.T
            gap = min(100, width+22)/2
            if np.any((abs(x)<12) & (abs(z)<10) & (abs(abs(y)-gap-4)<5)):
                continue
            if np.any((abs(x)<19) & (z>10) & (z<66) & (abs(abs(y)-gap-12)<11)):
                continue
            if part == 'handle' and np.any((abs(x)<12) & (abs(z)<10) &
                                            (np.linalg.norm(points[:, :2]-center, axis=1)<radius+1)):
                continue
            if segment is not None and support > 1.:
                # Sweep the open fingers down the approach ray. Do not drop
                # discarded walls and neighbouring objects from this test.
                ox, oy, oz = ((segment.obstacles-origin) @ rot.as_matrix()).T
                pad = (abs(ox)<13) & (oz>-11) & (abs(abs(oy)-gap-4)<5)
                shank = (abs(ox)<20) & (oz>9) & (abs(abs(oy)-gap-12)<11)
                if np.any(pad | shank):
                    continue
            score = 100*opposition - .16*width - .10*abs(yaw) - .22*abs(tilt)
            if part == 'handle' and tilt in (10, 15, 25):
                score += 12
            proposals.append(Candidate('handle' if part == 'handle' else 'body', center if mug else target,
                                       origin, rot, width, score, top, support, rim))
    if part == 'auto' and mug:
        try:
            proposals.extend(candidates(points, 'handle', strategy, segment=segment))
        except VisionError:
            pass  # Only auto may fall back to a body grasp.
    if not proposals:
        raise VisionError('没有满足开度、对夹支撑和指垫净空的候选姿态', 'GRIPPER_CLEARANCE')
    return sorted(proposals, key=lambda c: -c.score)
