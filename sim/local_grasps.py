"""Local RGB-D grasp proposals, in world mm. No IK or motion authorization."""
from collections import Counter
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from . import grasp_planner as planner
from .perception import Segment, VisionError


@dataclass(kw_only=True)
class LocalCandidate(planner.Candidate):
    opening_mm: float

    def describe(self):
        return {**super().describe(), 'opening_mm': self.opening_mm}


# Pitch is about the closing axis: the two fingers stay level even at 70°.
_TILTS = {'top': (0,), 'tilted': (15, -15, 25, -25, 40, -40), 'side': (70, -70)}
_EXTRA = np.array([22., 12., 6., 32.])


def _body(points, ring, support):
    top = ring.height if ring else np.percentile(points[:, 2], 99.5)
    if ring:
        radial = np.linalg.norm(points[:, :2]-ring.center, axis=1)
        points = points[(radial <= ring.radius+1) & (points[:, 2] <= top+2)]
    xy = points[:, :2]
    angles = planner._directions(xy)
    # Keep one payload reference across yaw, pitch and eccentric contact slices.
    basis = Rotation.from_euler('z', angles[0], degrees=True).as_matrix()[:2, :2]
    center = ring.center if ring else np.percentile(xy @ basis, [.3, 99.7], axis=0).mean(0) @ basis.T
    yaws = []
    for a in [*angles, *range(-75, 91, 15)]:
        yaw = (a+90) % 180-90
        if all(abs((yaw-b+90) % 180-90) >= 4 for b in yaws):
            yaws.append(yaw)
    mid = max(support + .52*(top-support), top-55)
    # Include high grasps for a protruding object. The palm may need to clear
    # a load above the contact band, not just the top of the selected part.
    heights = [mid, support+.34*(top-support), top-22, top-15, top-8, top-4]
    return points, center, center, yaws, heights


def _handle(points, ring):
    if ring is None:
        raise VisionError('未识别到连续杯沿，不能确认杯把')
    delta = points[:, :2]-ring.center
    outside = (np.linalg.norm(delta, axis=1) > ring.radius+4) & (points[:, 2] <= ring.height+2)
    delta = delta[outside]
    if len(delta) < 25 or np.ptp(points[outside, 2]) < 12:
        raise VisionError('杯把点云不完整')
    outward = delta.mean(0)
    if np.linalg.norm(outward) < ring.radius:
        raise VisionError('无法分离单侧杯把')
    outward /= np.linalg.norm(outward)
    reach = delta @ outward
    end = np.percentile(reach, 98)
    lateral = delta @ np.array([-outward[1], outward[0]])
    if end-ring.radius < 15 or np.percentile(reach, 1) < ring.radius-3 or np.ptp(lateral) > 24:
        raise VisionError('杯把与杯身之间没有可靠的指垫净空')
    tip = points[outside][reach > end-7]
    yaw = np.degrees(np.arctan2(outward[1], outward[0]))
    target = ring.center + outward*(end+np.percentile(reach[reach > end-7], 2))/2
    return tip, ring.center, target, [yaw, yaw-8, yaw+8], np.percentile(tip[:, 2], [50, 30, 70])


def _seeds(region, part, strategy, segment, ring, top):
    points, center, target, yaws, heights = region
    support = segment.support_mm
    tilts = [t for k, values in _TILTS.items() if strategy in ('auto', k) for t in values]
    xy = points[:, :2]-target
    top_only = np.ptp(points[:, 2]) < 3.
    for yaw in yaws:
        basis = Rotation.from_euler('z', yaw, degrees=True).as_matrix()[:2, :2]
        normal = basis[:, 1]
        along, across = (xy @ basis).T
        seen = []
        for height in heights:
            height = max(height, support+12.)
            if any(abs(height-last) < 3 for last in seen):
                continue
            seen.append(height)
            dz = points[:, 2]-height
            # Estimate width at the pads, not at a wider base or shoulder.
            # A top-only depth image can still supply the opposing silhouette.
            band = abs(dz) <= 10
            if (band.sum() < 16 or across[band].min() > -3 or across[band].max() < 3
                    or (ring and part == 'body')):
                band = np.ones(len(points), bool)
            width, quality = planner._support(xy[band], normal)
            if not 6 <= width <= 96 or quality < .25:
                continue
            shift = np.percentile(across[band], [.4, 99.6]).mean()
            if ring and part == 'body':
                # One camera may see only the near arc of the wall.
                shift, width = 0., 2*ring.radius
            strips = [abs(across-shift-sign*width/2) < 2.5 for sign in (-1, 1)]
            opposed = all(np.any(strip & (abs(along) <= 12)) for strip in strips)
            for tilt in tilts:
                if part == 'handle' and tilt < 0:
                    continue  # Approach from outside the annulus only.
                rot = Rotation.from_euler('xyz', [0, tilt, yaw], degrees=True)
                s, c = rot.as_matrix()[2, [0, 2]]
                # Lowest pad or shank corner, including 1 mm floor clearance.
                if height-support < 1+max(12*abs(s)+10*c, 19*abs(s)-10*c):
                    continue
                offset = 0.
                if part == 'handle':
                    # Even behind an occlusion keep pad AND shank outside the
                    # fitted wall. Shift only as far as the measured tip allows.
                    extent = max(12*c+10*abs(s), 19*c-10*abs(s))
                    offset = max(0., ring.radius+1+extent - (target-center) @ basis[:, 0])
                    if offset > np.percentile(along, 98):
                        continue
                origin = np.r_[target+normal*shift+basis[:, 0]*offset, height]
                x = (along-offset)*c+dz*s
                z = dz*c-(along-offset)*s
                pad = (abs(x) <= 12) & (abs(z) <= 10)
                hits = min(np.count_nonzero(pad & strip) for strip in strips)
                if not hits and (part == 'handle' or not opposed):
                    continue
                # Touching just the visible lid is not evidence of side contact.
                contact = 0. if top_only else min(hits/8, 1.)
                score = (75*quality + 15*contact - .12*width - .20*abs(tilt)
                         - .22*abs(height-heights[0]) - .05*abs(yaw) - abs(shift) - offset)
                yield LocalCandidate(part, center, origin, rot, float(width), float(score), top,
                                     support, segment.rim_mm, bool(ring and ring.loaded),
                                     opening_mm=min(100., width+22))


def _occupied(points, support):
    # Count distinct spatial observations, not repeated pixels from fused frames.
    # The horizontal support itself is handled analytically in _seeds.
    points = points[np.isfinite(points).all(1) & (points[:, 2] > support+1)]
    cells = np.floor(points/1.5).astype(np.int64)
    cells -= cells.min(0)
    keys = np.ravel_multi_index(cells.T, cells.max(0)+1)
    return points[np.unique(keys, return_index=True)[1]]


def _screen(seeds, cloud):
    """Batch poses and openings. Bound the pose × cloud work arrays per tile."""
    for start in range(0, len(seeds), 24):
        batch = seeds[start:start+24]
        xyz = np.stack([g.xyz for g in batch])
        rot = np.stack([g.rotation.as_matrix() for g in batch])
        width = np.array([g.width for g in batch])[:, None]
        opening = np.minimum(100., width+_EXTRA)
        # Same straight pregrasp ray as skill_executor._actions. The arc and
        # actual closed-jaw contacts remain the physical planner's responsibility.
        distance = np.maximum(60., batch[0].height-xyz[:, 2]+30.)
        if batch[0].rim_mm > batch[0].support_mm:
            distance = np.maximum(distance, (batch[0].rim_mm+35-xyz[:, 2])/rot[:, 2, 2])
        travel = distance[:, None]
        counts = np.zeros_like(opening, dtype=int)
        near = np.zeros_like(counts)
        for i in range(0, len(cloud), 4096):
            local = (cloud[i:i+4096]-xyz[:, None, :]) @ rot
            x, y, z = local.transpose(2, 0, 1)
            a, b = abs(x), abs(y)
            # Taper the palm towards its ends (gripper_base convex hull),
            # rather than vetoing the entire enclosing box behind the TCP.
            palm = ((z > 63) & (z < 128+travel) & (b < 82) & (b+1.2*(z-travel-83) < 83)
                    & (x > -43+.39*b) & (x < 34-.30*b) & (a < 11+2.6*(z-63)))
            # Piper X MJCF pad/shank half-extents 12/4/10 and 19/10/28.
            # Sweep open along +Z, then close along ±Y at the endpoint only.
            pad = (a < 13) & (z > -11) & (z < 11+travel)
            shank = (a < 20) & (z > 9) & (z < 67+travel)
            close_pad = (z < 11) & (b > width/2+1)
            close_shank = (z < 67) & (b > width/2+1)
            for j, gap in enumerate(opening.T):
                half = gap[:, None]/2
                hits = (palm | (pad & (b < half+9) & ((b > half-1) | close_pad))
                        | (shank & (b < half+23) & ((b > half+1) | close_shank)))
                counts[:, j] += hits.sum(1)
                # A further 3 mm outside each finger is a preference, not a veto.
                fringe = ((pad & (b >= half+9) & (b < half+12))
                          | (shank & (b >= half+23) & (b < half+26)))
                near[:, j] += fringe.sum(1)
        for g, gaps, hits, margins in zip(batch, opening, counts, near):
            # A lone depth speck is weak evidence, not a wall. Penalize it;
            # several occupied cells anywhere in the sweep veto this opening.
            used = set()
            for gap, n, fringe in zip(gaps, hits, margins):
                if gap in used or n >= 3:
                    continue
                used.add(gap)
                score = g.score - 5*n - min(5., fringe/3) - .40*abs(gap-gaps[0])
                yield replace(g, score=float(score), opening_mm=float(gap))


def _shortlist(options):
    # Endpoint IK has a small budget. Do not spend it retrying exactly the
    # same pose at four openings. Reserve alternatives for every approach.
    directions, poses, taken = set(), set(), Counter()
    selected = []
    for g in sorted(options, key=lambda g: -g.score):
        _, pitch, yaw = np.rint(g.rpy)
        kind = 'top' if pitch == 0 else 'side' if abs(pitch) >= 65 else 'tilted'
        direction = (g.part, pitch, yaw)
        pose = (*direction, g.xyz[2])
        variant = 'gap' if pose in poses else 'height' if direction in directions else 'direction'
        bucket = (g.part, kind, variant)
        if taken[bucket] >= (10 if variant == 'direction' else 4):
            continue
        taken[bucket] += 1
        directions.add(direction)
        poses.add(pose)
        g.score -= {'direction': 0, 'height': 4, 'gap': 8}[variant]
        selected.append(g)
    return sorted(selected, key=lambda g: -g.score)


def propose(segment: Segment, obstacles_mm, part='auto', strategy='auto', *,
            keep_upright=False) -> list[planner.Candidate]:
    """Rank local candidates; obstacles_mm includes the target but neither arm."""
    points = segment.points
    top = float(np.percentile(points[:, 2], 99.5))
    ring = planner.ring_profile(points, segment.support_mm)
    if ring and ring.loaded and not keep_upright:
        raise VisionError('检测到突出物，搬运时必须保持直立', 'SEGMENTATION_FAILED')
    seeds = []
    if part in ('auto', 'body'):
        body = _body(points, ring, segment.support_mm)
        seeds.extend(_seeds(body, 'body', strategy, segment, ring, top))
    if part == 'handle' or (part == 'auto' and ring):
        try:
            handle = _handle(points, ring)
        except VisionError:
            if part == 'handle':
                raise
        else:
            seeds.extend(_seeds(handle, 'handle', strategy, segment, ring, top))
    cloud = _occupied(np.vstack((points, obstacles_mm)), segment.support_mm)
    options = _shortlist(_screen(seeds, cloud))
    if not options:
        raise VisionError('没有满足开度、对夹支撑和接近净空的候选姿态', 'GRIPPER_CLEARANCE')
    return options
