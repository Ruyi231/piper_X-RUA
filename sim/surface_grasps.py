"""Optional parallel-jaw hypotheses on measured surfaces, in mm.

No scene, object classes, part detector, goal, arm or robot controller here.
A candidate is an optical hypothesis only. It is not a plan or permission.
"""
from collections import Counter
from dataclasses import dataclass, replace

import numpy as np
from scipy.spatial.transform import Rotation

from .perception import Segment, spatial_samples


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


def _tilts(strategy, *, outward, dense=False):
    # Pitch about the closing axis leaves both fingers level. An outward
    # approach constraint may discard samples, never add favoured angles.
    # Fixed views search one height; fusion spends its extra budget on
    # multiple heights, yaws and openings instead.
    angles = (10, 15, 22, 25, 40) if dense else (15, 25, 40)
    grid = {'top': (0,), 'tilted': [t for a in angles for t in (a, -a)], 'side': (70, -70)}
    return [t for kind, values in grid.items() if strategy in ('auto', kind)
            for t in values if not outward or t >= 0]


def _score(quality, contact, width, tilt, origin, center, mid):
    # Use the same payload reference for all contact regions. Horizontal
    # eccentricity increases load torque; a narrow grip is not itself better.
    lever = np.linalg.norm(origin[:2]-center)
    lost_margin = max(0., width+22-100)
    score = (75*quality + 15*contact - .22*abs(tilt) - .20*lever
             - .22*abs(origin[2]-mid) - .40*lost_margin)
    return round(float(score), 10)  # Ignore roundoff in equivalent rotations.


def _rank_key(g):
    # Break ties by pose, not discovery order. Opposite jaw directions are
    # equivalent for alignment with the nominal closing axis.
    return (-g.score, -abs(g.rotation.as_matrix()[1, 1]), *g.xyz,
            *g.rotation.as_quat(), g.width, getattr(g, 'opening_mm', 0.))


def closing_risk(points, grasp):
    """Compare the actual pad band with the silhouette and wider shank sweep."""
    local = (points-grasp.xyz) @ grasp.rotation.as_matrix()
    return _closing_evidence(*local.T, grasp.width)[0]


def _closing_evidence(x, y, z, expected):
    pad = (abs(x) <= 12) & (abs(z) <= 10)
    if np.count_nonzero(pad) < 16:
        return 'uncertain_width', 0.
    samples = spatial_samples(np.column_stack((x[pad], y[pad], z[pad])))
    band = samples[:, 1]
    if len(band) < 16:
        return 'uncertain_width', 0.
    for sign in (-1, 1):
        side = samples[sign*band > 2]
        # A tiny cluster straddling a voxel corner is still only one spot.
        if len(side) < 4 or max(np.ptp(side[:, 0]), np.ptp(side[:, 2])) < 1.5:
            return 'uncertain_width', 0.
    low, high = np.percentile(band, [.4, 99.6])
    width = high-low
    if abs(width-expected) > 2 or abs(high+low) > 3:
        return 'uncertain_width', 0.
    # The shank's inner face is recessed just 2 mm from each pad. Keep
    # 1 mm for compliance and registration; ignore isolated depth specks.
    reach = abs(y[(abs(x) < 20) & (z > 9) & (z < 67)])
    if np.count_nonzero((reach > width/2+1) & (reach < expected/2+34)) >= 3:
        return 'shank_clearance', 0.
    # Symmetric pad distances reduce the push before bilateral contact.
    return None, 1.-abs(high+low)/3


@dataclass(kw_only=True)
class LocalCandidate(Candidate):
    opening_mm: float

    def describe(self):
        return {**super().describe(), 'opening_mm': self.opening_mm}


_EXTRA = np.array([22., 12., 6., 32.])


def _sections(points, support, *, center=None, top=None):
    if top is None:
        top = np.percentile(points[:, 2], 99.5)
    xy = points[:, :2]
    angles = _directions(xy)
    # Keep one payload reference across yaw, pitch and eccentric contact slices.
    basis = Rotation.from_euler('z', angles[0], degrees=True).as_matrix()[:2, :2]
    if center is None:
        center = np.percentile(xy @ basis, [.3, 99.7], axis=0).mean(0) @ basis.T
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


def _seeds(region, part, strategy, segment, top, *, diameter=0., exclusion=0., reference_z=None, loaded=False):
    """Optional measured width or radial exclusion, independent of the part label."""
    points, center, target, yaws, heights = region
    support = segment.support_mm
    tilts = _tilts(strategy, outward=exclusion > 0)
    mid = support + .52*((reference_z if reference_z is not None else top)-support)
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
                    or diameter > 0):
                band = np.ones(len(points), bool)
            width, quality = _support(xy[band], normal)
            if not 6 <= width <= 96 or quality < .25:
                continue
            shift = np.percentile(across[band], [.4, 99.6]).mean()
            if diameter > 0:
                # One camera may see only the near arc of the wall.
                shift, width = 0., diameter
            strips = [abs(across-shift-sign*width/2) < 2.5 for sign in (-1, 1)]
            opposed = all(np.any(strip & (abs(along) <= 12)) for strip in strips)
            for tilt in tilts:
                rot = Rotation.from_euler('xyz', [0, tilt, yaw], degrees=True)
                s, c = rot.as_matrix()[2, [0, 2]]
                # Lowest pad or shank corner, including 1 mm floor clearance.
                if height-support < 1+max(12*abs(s)+10*c, 19*abs(s)-10*c):
                    continue
                offset = 0.
                if exclusion > 0:
                    # Even behind an occlusion keep pad AND shank outside the
                    # fitted wall. Shift only as far as the measured tip allows.
                    extent = max(12*c+10*abs(s), 19*c-10*abs(s))
                    offset = max(0., exclusion+1+extent - (target-center) @ basis[:, 0])
                    if offset > np.percentile(along, 98):
                        continue
                origin = np.r_[target+normal*shift+basis[:, 0]*offset, height]
                x = (along-offset)*c+dz*s
                z = dz*c-(along-offset)*s
                pad = (abs(x) <= 12) & (abs(z) <= 10)
                hits = min(np.count_nonzero(pad & strip) for strip in strips)
                if not hits and (exclusion > 0 or not opposed):
                    continue
                # Touching just the visible lid is not evidence of side contact.
                contact = 0. if top_only else min(hits/8, 1.)
                score = _score(quality, contact, width, tilt, origin, center, mid)
                yield LocalCandidate(part, center, origin, rot, float(width), float(score), top,
                                     support, segment.rim_mm, loaded,
                                     opening_mm=min(100., width+22))


def _occupied(points, support):
    # Count distinct spatial observations, not repeated pixels from fused frames.
    # The horizontal support itself is handled analytically in _seeds.
    points = points[np.isfinite(points).all(1) & (points[:, 2] > support+1)]
    if not len(points):
        return points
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
        # Only screen the local approach. The caller chooses the actual path.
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
    for g in sorted(options, key=_rank_key):
        _, pitch, yaw = np.rint(g.rpy)
        kind = 'top' if pitch == 0 else 'side' if abs(pitch) >= 65 else 'tilted'
        direction = (pitch, yaw)
        pose = (*direction, *g.xyz)
        variant = 'gap' if pose in poses else 'position' if direction in directions else 'direction'
        bucket = (kind, variant)
        if taken[bucket] >= (10 if variant == 'direction' else 4):
            continue
        taken[bucket] += 1
        directions.add(direction)
        poses.add(pose)
        selected.append(g)
    return selected


def propose(segment: Segment, obstacles_mm) -> list[LocalCandidate]:
    """Sample orientations, cross-sections and gaps without an object template."""
    points = segment.points
    # Fit and quantize occupancy in local coordinates. Otherwise both the
    # voxel grid and exact ties on symmetric surfaces depend on table origin.
    origin = (points.min(0) + points.max(0)) * .5
    origin[2] = segment.support_mm
    points = np.round(points-origin, 8)
    obstacles_mm = np.round(obstacles_mm-origin, 8)
    segment = replace(segment, points=points, obstacles=obstacles_mm, support_mm=0.,
                      rim_mm=segment.rim_mm-origin[2])
    top = float(np.percentile(points[:, 2], 99.5))
    region = _sections(points, segment.support_mm, top=top)
    seeds = list(_seeds(region, 'surface', 'auto', segment, top))
    cloud = _occupied(np.vstack((points, obstacles_mm)), segment.support_mm)
    return [replace(g, xyz=g.xyz+origin, center=g.center+origin[:2], height=g.height+origin[2],
                    support_mm=origin[2], rim_mm=g.rim_mm+origin[2])
            for g in _shortlist(_screen(seeds, cloud))]
