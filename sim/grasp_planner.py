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
    loaded: bool = False
    release_min: float = 0.

    @property
    def rpy(self):
        return self.rotation.as_euler('xyz', degrees=True)

    @property
    def approach(self):
        return -self.rotation.as_matrix()[:, 2]

    def describe(self):
        return dict(part=self.part, release_min_mm=self.release_min, protruding_load=self.loaded,
                    support_mm=self.support_mm, rim_mm=self.rim_mm,
                    xyz_mm=self.xyz.tolist(), rpy_deg=self.rpy.tolist(),
                    approach=self.approach.tolist(), width_mm=self.width,
                    opening_mm=min(100., self.width+22), score=self.score)


@dataclass(frozen=True)
class Ring:
    center: np.ndarray
    radius: float
    height: float
    loaded: bool


def _circle_center(xy):
    return np.linalg.lstsq(np.c_[2*xy, np.ones(len(xy))], (xy**2).sum(1), rcond=None)[0][:2]


def _fit_band(xy):
    if len(xy) < 40:
        return None
    center = _circle_center(xy)
    radii = np.linalg.norm(xy-center, axis=1)
    inner, outer = np.percentile(radii, [10, 95])
    angles = np.arctan2(xy[:, 1]-center[1], xy[:, 0]-center[0])
    if not 14 < outer < 46 or outer-inner > 5 or np.count_nonzero(np.histogram(angles, 12, (-np.pi, np.pi))[0]) < 9:
        return None
    return center, outer


def ring_profile(points, support):
    """Find a horizontal annulus, including a shoulder below a protruding load."""
    z = points[:, 2]
    top = np.percentile(z, 99.5)
    tip = _fit_band(points[z > top-2.5, :2])
    # Dense horizontal cross-sections only; never fit a ring to an arbitrary
    # side wall. An upper load must fit inside the lower contour on all sides.
    levels, counts = np.unique(np.rint(z), return_counts=True)
    for i in np.argsort(-counts)[:10]:
        level = levels[i]
        if not support+20 < level < top-10 or counts[i] < 30:
            continue
        band = points[abs(z-level) < 1.5, :2]
        upper = points[z > level+5, :2]
        if len(upper) < 40:
            continue
        # Ignore central pixels contributed by the contents at the rim height.
        middle = _circle_center(band)
        r = np.linalg.norm(band-middle, axis=1)
        fit = _fit_band(band[r > .76*np.percentile(r, 95)])
        if fit is None:
            continue
        center, radius = fit
        bulk, edge = np.percentile(np.linalg.norm(upper-center, axis=1), [80, 99])
        if bulk >= .85*radius or edge > radius+2:
            continue
        lower = points[(z < level-5) & (z > support+4), :2]
        if np.count_nonzero(abs(np.linalg.norm(lower-center, axis=1)-radius) < 5) >= 40:
            return Ring(center, radius, level, True)
    return Ring(*tip, top, False) if tip else None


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


def closing_risk(points, grasp):
    """Compare the actual pad band with the silhouette and wider shank sweep."""
    x, y, z = ((points-grasp.xyz) @ grasp.rotation.as_matrix()).T
    band = y[(abs(x) <= 12) & (abs(z) <= 10)]
    if len(band) < 16 or np.count_nonzero(band < -2) < 4 or np.count_nonzero(band > 2) < 4:
        return 'uncertain_width'
    low, high = np.percentile(band, [.4, 99.6])
    width = high-low
    if abs(width-grasp.width) > 2 or abs(high+low) > 3:
        return 'uncertain_width'
    # The shank's inner face is recessed just 2 mm from each pad. Keep
    # 1 mm for compliance and registration; ignore isolated depth specks.
    reach = abs(y[(abs(x) < 20) & (z > 9) & (z < 67)])
    if np.count_nonzero((reach > width/2+1) & (reach < grasp.width/2+34)) >= 3:
        return 'shank_clearance'
    return None


def candidates(points, part='auto', strategy='auto', *, segment=None, ring=None, upper_band=False):
    support = segment.support_mm if segment else 0.
    rim = segment.rim_mm if segment else 0.
    top = np.percentile(points[:, 2], 99.5)
    ring = ring or ring_profile(points, support)
    if part == 'handle' and ring is None:
        raise VisionError('未识别到连续杯沿，不能确认杯把')
    if ring:
        center, radius = ring.center, ring.radius
        radial = np.linalg.norm(points[:, :2]-center, axis=1)
        handle = points[(radial > radius+4) & (points[:, 2] <= ring.height+2)]
        shape = points[(radial < radius+1) & (points[:, 2] <= ring.height+2)]
    else:
        shape = points
    xy = shape[:, :2]
    height = support + max(15., ((ring.height if ring else top)-support)*.52)
    # Piper X: the palm begins about 62 mm behind the TCP. Leave a
    # clearance reserve while retaining pad overlap on the supporting wall.
    height = max(height, points[:, 2].max()-55)
    if upper_band:
        # Put the shoulder inside the pad band, not alongside the finger shank.
        height = max(height, top-8.)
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
        if ring and part != 'handle':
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
            if np.any((abs(x)<30) & (abs(y)<45) & (z>58)):
                continue
            if ring and ring.loaded and part != 'handle' and height > ring.height:
                continue
            gap = min(100, width+22)/2
            if np.any((abs(x)<12) & (abs(z)<10) & (abs(abs(y)-gap-4)<5)):
                continue
            if np.any((abs(x)<19) & (z>10) & (z<66) & (abs(abs(y)-gap-12)<11)):
                continue
            if part == 'handle' and np.any((abs(x)<12) & (abs(z)<10) &
                                            (np.linalg.norm(points[:, :2]-center, axis=1)<radius+1)):
                continue
            if segment is not None:
                # Descend with open fingers, then sweep both jaws inwards.
                # Unlike the selected surface, obstacles may not touch pads.
                ox, oy, oz = ((segment.obstacles-origin) @ rot.as_matrix()).T
                b = abs(oy)
                pad = (abs(ox)<13) & (oz>-11) & (b<gap+9) & (b > np.where(oz<11, width/2-1, gap-1))
                shank = (abs(ox)<20) & (oz>9) & (b<gap+23) & (b > np.where(oz<67, width/2+1, gap+1))
                if np.any((pad | shank) & (oz < max(75., top-height+35.))):
                    continue
            score = 100*opposition - .16*width - .10*abs(yaw) - .22*abs(tilt)
            if part == 'handle' and tilt in (10, 15, 25):
                score += 12
            proposals.append(Candidate('handle' if part == 'handle' else 'body', center if ring else target,
                                       origin, rot, width, score, top, support, rim, bool(ring and ring.loaded)))
    if part == 'auto' and ring and not upper_band:
        try:
            proposals.extend(candidates(points, 'handle', strategy, segment=segment, ring=ring))
        except VisionError:
            pass  # Only auto may fall back to a body grasp.
    if not proposals:
        raise VisionError('没有满足开度、对夹支撑和指垫净空的候选姿态', 'GRIPPER_CLEARANCE')
    return sorted(proposals, key=lambda c: -c.score)
