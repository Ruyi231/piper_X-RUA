"""A proposed rigid motion of measured surfaces, never a simulated attachment."""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from shared.feedback import Hold
from .depth_evidence import appeared, stereo
from .perception import MAX_HEIGHT, MAX_SPAN, spatial_samples
from .safety import reject


PICKUP_RADIUS = .12


def tcp_frame(data, arm):
    site = data.site(arm+'_tcp')
    return site.xpos, site.xmat.reshape(3, 3)


@dataclass(frozen=True)
class Support:
    """Observed horizontal support at the start of this plan, never carried."""
    level: float
    origin: np.ndarray
    axes: np.ndarray

    @classmethod
    def detect(cls, world, data, arm):
        origin, axes = tcp_frame(data, arm)
        ids = world.tree.query_ball_point(origin, .14)
        xyz = world.points[ids]
        x, y, dz = (xyz-origin).T
        r = np.hypot(x, y)
        below = (dz < -.012) & (r >= .05) & (r <= .11)
        if below.sum() < 200:
            return None
        # A narrow rim, shelf edge, or a second compact article is not a
        # support. Require area in both directions well beyond a grasp patch.
        heights = xyz[below, 2]
        bins = np.rint(heights*1000).astype(int)
        level = np.median(heights[bins == np.bincount(bins).argmax()])
        flat = below & (abs(xyz[:, 2]-level) <= .0005)
        counts, _, _ = np.histogram2d(np.arctan2(y[flat], x[flat]), r[flat], bins=(12, 4),
                                      range=((-np.pi, np.pi), (.05, .11)))
        if (np.count_nonzero((counts >= 4).all(axis=1)) < 9 or
                np.ptp(xyz[flat, :2], axis=0).min()*1000 <= MAX_SPAN):
            return None
        return cls(float(level), origin.copy(), axes.copy())

    def separating(self, obstacles, local, origin, axes, margin):
        # Allow only pre-existing support proximity while separating normally.
        # A new contact, sideways drag, tip or penetration is still a collision.
        start = local @ self.axes.T + self.origin
        delta = local @ axes.T + origin - start
        return ((abs(obstacles[:, 2]-self.level) <= .0005) &
                (start[:, 2] > self.level+.0005) & (np.linalg.norm(start-obstacles, axis=1) < margin) &
                (delta[:, 2] >= -1e-6) & (np.linalg.norm(delta[:, :2], axis=1) <= .0001))


def _nearby(world, origin, radius):
    ids = np.asarray(world.tree.query_ball_point(origin, radius), dtype=int)
    # Partition for connectivity only. All support returns remain obstacles.
    if world.support:
        ids = ids[abs(world.points[ids, 2]-world.support.level) > .0005]
    return ids


def _components(count, pairs):
    graph = coo_matrix((np.ones(len(pairs), bool), tuple(pairs.T)), shape=(count, count))
    return connected_components(graph, directed=False, return_labels=True)[1]


def _single_core(samples, edges, *, registered=None):
    # Four millimetres connects sparse silhouettes, but must not bridge two
    # well sampled bodies across a gap. Require a single dense core as well.
    delta = samples[edges[:, 0]] - samples[edges[:, 1]]
    core = _components(len(samples), edges[np.sum(delta*delta, axis=1) <= 3.25**2])
    sizes = np.bincount(core)
    if registered is not None:
        # A previously measured patch may split/rejoin at a silhouette.
        # It is not a competing core if *every* sample registers tightly.
        exact = np.bincount(core, weights=registered) == sizes
        exact[sizes.argmax()] = False
        sizes = sizes[~exact]
    return np.count_nonzero(sizes >= 25) == 1


def _radial_coverage(dx, dy):
    """Can nine of twelve 30° sectors each contain three observations?

    Sweep the phase rather than starting at a fixed world angle. A sector
    loses its own returns and gains the next sector's. Only its final three
    losses and first three gains can change the three-return predicate.
    """
    if len(dx) < 27:
        return False
    angles = np.sort((np.arctan2(dy, dx)*(6/np.pi)) % 12.)
    edges = np.arange(13)
    cuts = np.searchsorted(angles, edges)
    # Sample the open intervals between simultaneous crossings. Rounding
    # only groups numerical ties on an angular scale below 1e-7 degrees.
    index = cuts[:, None]+np.arange(-3, 3)
    phases = (angles[index.clip(0, len(angles)-1)] % 1.).round(9)
    bounds = np.unique(np.r_[0., phases.ravel(), 1.])
    phase = (bounds[1:]+bounds[:-1])/2
    bins = edges + phase[:, None]
    counts = np.diff(np.searchsorted(np.r_[angles, angles+12.], bins), axis=1)
    return np.any((counts >= 3).sum(axis=1) >= 9)


def _within_faces(local, dz, axes, half_width, *, world, origin):
    """Are both measured sides continuous down to the lowest returns?

    Long corners can extend radially beyond half the gap while remaining
    *between* the pads. Do not use this interpretation for tilted closing
    axes, overhangs, missing profiles or an enclosing lower ledge.
    """
    x, y = local[:, :2].T
    if abs(axes[2, 1]) > .05 or np.max(abs(y)) > half_width+1.:
        return False
    # Independent samples on both sides in every <=4 mm height interval,
    # from the pad centre down. One vertical line cannot establish width.
    low = dz.min()
    # Prevent a rigid rotation's roundoff from adding an entire 4 mm bin.
    bands = np.linspace(low, 0., int(np.ceil(round(-low, 9)/4.))+1)
    sparse = None
    for sign in (-1, 1):
        # Compare a protrusion to the actual contact-level outline, not
        # the percentile width inside the narrower optical pad corridor.
        side = sign*y
        if side[dz < -12].max() > side[abs(dz) <= 10].max(initial=0.)+.5:
            return False
        face = (abs(x) <= 12.) & (abs(y*sign-half_width) <= 1.) & (dz <= 0.)
        # Count distinct transverse cells, never pixels along the same line.
        cells, _, _ = np.histogram2d(x[face], dz[face], bins=(np.linspace(-12., 12., 17), bands))
        missing = (cells > 0).sum(axis=0) < 3
        if missing.any():
            if sparse is not None:  # require one full independent metric profile
                return False
            sparse = sign
    if sparse is None:
        return True
    # For one oblique face, consecutive valid pixels can straddle an entire
    # band. Check the raw calibrated returns; never interpolate the surface.
    offset = sparse*half_width
    face = (abs(x) <= 12.) & (abs(y-offset) <= .25) & (dz <= 10.)
    observed = (local[face]/1000.) @ axes.T + origin
    return world.face_crossings(observed, origin, axes, offset/1000., origin[2]+low/1000.)


def pickup_indices(world, data, arm, width_mm, *, evidence=None):
    """Require one compact connected surface at BOTH jaw faces, not a TCP crop.

    Index the original returns so that even a nearby unassigned point remains
    an obstacle. No object identity, mesh, segmentation label or simulated pose.
    """
    def unresolved(reason):
        if evidence is not None:
            evidence['reason'] = reason
        return None

    origin, axes = tcp_frame(data, arm)
    radius = PICKUP_RADIUS
    ids = _nearby(world, origin, radius)
    if len(ids) < 25:
        return unresolved('sparse_surface')
    points = world.points[ids]*1000
    local = (points-origin*1000) @ axes
    x, y, z = local.T
    face = (abs(x) <= 12) & (abs(z) <= 11) & (abs(abs(y)-width_mm/2) <= 3)
    # Distinct observed cells by signed TCP Y. These are not measured
    # contacts; a later bilateral close is still required.
    cells = [len(spatial_samples(local[face & (y*sign > 0)])) for sign in (-1, 1)]
    if evidence is not None:
        evidence['pad_cells'] = cells
    if min(cells) < 3:
        return unresolved('missing_pad_support')

    graph = _surface_graph(points)
    if graph is None:
        return unresolved('insufficient_topology')
    samples, pairs, components, labels = graph
    votes = np.bincount(labels[face])
    label = votes.argmax()
    chosen = labels == label
    # Competing components, clipped components and merged enclosures stay put.
    if (votes.sum()-votes[label] >= 3 or np.count_nonzero(components == label) < 25 or
            min(len(spatial_samples(local[chosen & face & (y*sign > 0)])) for sign in (-1, 1)) < 3):
        return unresolved('ambiguous_components')
    edges = pairs[components[pairs[:, 0]] == label]
    if not _single_core(samples, edges):
        return unresolved('ambiguous_components')
    target = points[chosen]
    span = np.ptp(target, axis=0)
    base = world.support.level*1000 if world.support else 0.
    if (np.linalg.norm(local[chosen], axis=1).max() >= radius*1000-4 or
            span.max() > MAX_SPAN or span[:2].min() > 100 or target[:, 2].min() < base or
            target[:, 2].max()-base > MAX_HEIGHT):
        return unresolved('uncertain_extent')
    # A fragmented silhouette or a surrounding lower rim may be a different
    # instance (e.g. picking a protruding object out of an enclosure). Never
    # convert an uncertain grouping into clearance for a return path.
    others = points[~chosen]
    fragments = others[((others >= target.min(axis=0)-4) & (others <= target.max(axis=0)+4)).all(axis=1)]
    if len(fragments) >= 12:
        # Do not add isolated silhouette specks on opposite sides together.
        # Veto even a loosely connected rival, or substantial fragmentation.
        # None of these points (even a single pixel) ever leaves the static tree.
        if len(fragments) > .02*np.count_nonzero(components == label):
            return unresolved('fragmented_surface')
        nearby = cKDTree(fragments).query_pairs(8., output_type='ndarray')
        if np.bincount(_components(len(fragments), nearby)).max() >= 12:
            return unresolved('fragmented_surface')
    dx, dy, dz = (target-origin*1000).T
    lower = (dz < -12) & (np.hypot(dx, dy) > width_mm/2+5)
    if _radial_coverage(dx[lower], dy[lower]) and not _within_faces(
            local[chosen], dz, axes, width_mm/2, world=world, origin=origin):
        return unresolved('surrounding_surface')
    return ids[chosen]


def _surface_graph(points):
    # Bound memory with 1 mm voxels. Use a metric graph rather than joining
    # diagonally adjacent, potentially distant points in large voxels.
    if len(points) < 25:
        return None
    cells = np.floor(points).astype(int)
    cells -= cells.min(axis=0)
    keys = np.ravel_multi_index(cells.T, cells.max(axis=0)+1)
    _, keep, inverse = np.unique(keys, return_index=True, return_inverse=True)
    if not 25 <= len(keep) <= 32000:
        return None
    samples = points[keep]
    pairs = cKDTree(samples).query_pairs(4., output_type='ndarray')
    components = _components(len(samples), pairs)
    return samples, pairs, components, components[inverse]


def _masked_bridge(world, reference, origin, axes, patches):
    """Separate exact patches need a measured explanation for the split."""
    hidden = world.robot_occlusion(reference @ axes.T + origin)
    graph = _surface_graph(reference[hidden]*1000)
    if graph is None:
        return False
    samples, _, labels, _ = graph
    # One continuous part of the pickup surface, now behind the robot,
    # must join every patch. Never interpolate across a hole in the anchor.
    bridges = np.bincount(labels) >= 25
    for patch in patches:
        gap, _ = patch.query(samples/1000, distance_upper_bound=.004)
        bridges &= np.bincount(labels, weights=np.isfinite(gap)) >= 3
    return bridges.any()


def _anchored_tangents(reference, points, normals, *, reach=.008, gap=.005):
    """Check each measured tangent against independent *pickup* samples.

    The current photo can explain a grazing edge, not grow the fixed anchor.
    A single nearby point or line, even repeated, does not establish a plane.
    """
    if len(points) != len(normals):
        return False
    for point, normal in zip(points, normals):
        delta = reference.data[reference.query_ball_point(point, reach)]-point
        plane = delta[abs(delta @ normal) <= .0002]
        if not len(plane) or np.linalg.norm(plane, axis=1).min() > gap:
            return False
        cells = spatial_samples(plane*1000, pitch=1.)
        if len(cells) < 6 or np.linalg.svd(cells-cells.mean(0), compute_uv=False)[1] < 2.:
            return False
    return True


def _supported_transition(reference, points):
    """A newly occupied ray also needs 2-D support on the fixed surface.

    Bound normal error separately: a second parallel sheet is not a grazing
    sample. Near an edge a single tangent is poorly defined, so keep the
    full 3-D registration check and require optical evidence as well.
    """
    for pt in points:
        neighbours = reference.data[reference.query_ball_point(pt, .008)]
        d = spatial_samples((neighbours-pt)*1000, pitch=1.)
        if len(d) < 4:
            return False
        centre = d.mean(axis=0)
        _, span, basis = np.linalg.svd(d-centre, full_matrices=False)
        error = abs(centre @ basis[-1])
        if span[1] < 2. or error > 1.5 or (span[-1] < .05 and error > .2):
            return False
    return True


@dataclass(frozen=True)
class Payload:
    arm: str
    tree: cKDTree  # observed points in the holder's TCP frame, metres
    radius: float
    anchor: int = 0  # original samples lead the array, never grow the registration target
    eyes: np.ndarray | None = None  # fixed RGB-D optical centres at pickup, TCP-local metres
    before: tuple = ()  # conservative pickup range tiles, fixed in WORLD, not a route mask

    @property
    def registration_radius(self):
        return self.radius+.024

    def refreshed(self, data, xyz):
        original = self.points_at(data)[:self.anchor or self.tree.n]
        return Payload.bind(data, self.arm, np.vstack((original, xyz)), len(original), self.eyes, self.before)

    def rebind(self, data, arm):
        eyes = self.eyes
        if eyes is not None:
            origin, axes = tcp_frame(data, self.arm)
            dest, basis = tcp_frame(data, arm)
            eyes = (eyes @ axes.T + origin - dest) @ basis
        return Payload.bind(data, arm, self.points_at(data), self.anchor, eyes, self.before)

    @classmethod
    def bind(cls, data, arm, xyz, anchor=0, eyes=None, before=()):
        origin, axes = tcp_frame(data, arm)
        local = (xyz-origin) @ axes
        local.setflags(write=False)
        if eyes is not None:
            eyes.setflags(write=False)
        return cls(arm, cKDTree(local), float(np.linalg.norm(local, axis=1).max()), anchor, eyes, before)

    def points_at(self, data):
        origin, axes = tcp_frame(data, self.arm)
        return self.tree.data @ axes.T + origin

    def _shadowed(self, reference, points):
        """A change in viewpoint can reveal the far side of the same surface.

        Only consider returns inside the fixed pickup extents, behind a patch
        of measured foreground along a calibrated pickup ray. This is a test
        on real samples, not a volume to fill or to carve from the scene.
        """
        if self.eyes is None or (points < reference.min(axis=0)-.004).any() or (
                points > reference.max(axis=0)+.004).any():
            return False
        # Repeated pixels in one voxel are not independent occluders.
        _, keep = np.unique(np.floor(reference*1000), axis=0, return_index=True)
        if len(keep) < 3:
            return False
        for eye in self.eyes:
            if not np.isfinite(eye).all():
                return False
            rays = reference[keep]-eye
            ranges = np.linalg.norm(rays, axis=1)
            new = points-eye
            depth = np.linalg.norm(new, axis=1)
            if ranges.min() <= 0 or depth.min() <= 0:
                continue
            tree = cKDTree(rays/ranges[:, None])
            gap, idx = tree.query(new/depth[:, None], k=3)
            if (gap*depth[:, None] <= .00325).all() and (ranges[idx] < depth[:, None]-.004).all():
                return True
        return False

    def _moved_piece(self, world, reference, patch, xyz, gaps, witnesses, *, split=None):
        """Corroborate one disconnected patch. Never add synthetic pixels.

        A large split must already have a measured occlusion bridge and
        substantial two-way registration. A small strip lacks that evidence:
        it must stay inside the original 4 mm graph radius, with independent
        local surface support for each ambiguous pixel.
        """
        if not self.before or not stereo(self.eyes):
            return False
        fringe = gaps > .002
        # A bridge already certifies the same <=1 mm samples as the
        # all-tight split rule. Only the rest can need motion evidence.
        verify = xyz if split is None else xyz[gaps > .001]
        if not len(verify) or not appeared(self.before, verify).all() or fringe.sum() > 64:
            return False
        if split is None:
            if gaps.max() > .004 or not _supported_transition(reference, patch[fringe]):
                return False
        else:
            cells, primary = split
            # One graph interval plus the tight registration residual.
            if gaps.max() > .006 or np.median(cells) > .001 or np.mean(cells <= .002) < .9:
                return False
            if not fringe.any():
                return True
            if not primary and not self._shadowed(reference.data, patch[fringe]):
                return False
        return world.motion_supported(self.before, xyz[fringe], witnesses)

    def _check_facets(self, world, data, graph, reference, primary, visible, xyz, raw, matched):
        """Corroborate narrow native strips without growing a metric component."""
        if not self.before or not stereo(self.eyes) or matched.all():
            return
        samples, pairs, components, labels = graph
        count = np.bincount(components)
        far = np.bincount(labels, weights=raw > .004, minlength=len(count))
        pending = ~matched & ((count >= 3) & (far == 0))[labels]
        size = pending.sum()
        if not 0 < size <= 128:
            return
        pieces = np.unique(labels[pending])
        if len(pieces) > 8:
            return
        # A separate dense patch or one beyond two native intervals must
        # be joined by a measured part of the anchor behind the gripper.
        origin, axes = tcp_frame(data, self.arm)
        bridges = [visible]
        anchored = labels == primary
        for label in pieces:
            patch = (xyz[labels == label]-origin) @ axes
            if count[label] >= 25:
                edges = pairs[components[pairs[:, 0]] == label]
                if not _single_core(samples, edges):
                    return
            elif visible.query(patch, distance_upper_bound=.012)[0].min() < .012:
                continue
            bridges.append(cKDTree(patch))
            anchored |= labels == label
        if len(bridges) > 1 and not _masked_bridge(world, reference.data, origin, axes, bridges):
            return
        # Only the original primary or a measured occlusion bridge can
        # supply roots. An unbridged strip must prove even its near end.
        tight = anchored & (raw <= .002)
        if (pending & ~tight).sum() > 64:
            return
        roots = tight | ((labels == primary) & (raw <= .0025))
        near = raw <= .004
        normals = world.reobserved_facets(self.before, xyz[near], pending[near], tight[near], roots[near])
        if normals is not None and _anchored_tangents(
                reference, (xyz[pending & ~tight]-origin) @ axes, normals @ axes, reach=.010, gap=.004):
            matched[pending] = True

    def match(self, world, data):
        """Recover only fresh returns supported by the previous TCP-local surface.

        Pad occlusion can hide either side after pickup. Require substantial
        overlap in *both* directions, not arbitrary points near the wrist.
        Unmatched pixels stay in the static collision tree.
        """
        origin, axes = tcp_frame(data, self.arm)
        ids = _nearby(world, origin, self.registration_radius)
        if len(ids) < 25:
            return None
        local = (world.points[ids]-origin) @ axes
        graph = _surface_graph(local*1000)
        if graph is None:
            return None
        samples, pairs, components, labels = graph
        reference = cKDTree(self.tree.data[:self.anchor]) if self.anchor else self.tree
        dist, _ = reference.query(samples/1000)
        # Allow a changed viewpoint to reveal the contiguous silhouette, not
        # a second body or an arbitrary crop of nearby static obstacles.
        count = np.bincount(components)
        support = np.bincount(components, weights=dist <= .004)
        # A jaw can split off small, accurately registered patches. Only
        # a component that explains a substantial portion of the original
        # surface is eligible to establish identity; reject competing cores.
        candidates = np.flatnonzero((count >= 25) & (support >= .80*count))
        if len(candidates) > 8:
            return None
        patches = {}
        for label in candidates:
            core = components == label
            candidate = cKDTree(samples[core]/1000)
            back, _ = candidate.query(reference.data, distance_upper_bound=.004)
            if np.isfinite(back).mean() < .15:
                continue
            if np.median(dist[core]) > .0025:
                return None
            far = core & (dist > .018)
            if far.any():
                edges = pairs[core[pairs[:, 0]]]
                if (not _single_core(samples, edges, registered=dist <= .002) or
                        not self._shadowed(reference.data, samples[far]/1000)):
                    return None
            patches[label] = candidate
        if not patches:
            return None
        primary = max(patches, key=lambda label: patches[label].n)
        visible = patches[primary]
        previous = cKDTree(self.tree.data[self.anchor:]) if self.anchor else None
        raw, _ = reference.query(local)
        xyz = world.points[ids]
        witnesses = xyz[raw <= .002]
        if len(patches) > 1:
            if not _masked_bridge(world, reference.data, origin, axes, patches.values()):
                return None
            for label in patches:
                cells = dist[components == label]
                if (cells <= .001).all():
                    continue
                member = labels == label
                patch, fixed = local[member], raw[member]
                if self._moved_piece(world, reference, patch, xyz[member], fixed, witnesses,
                                     split=(cells, label == primary)):
                    continue
                # Sparse views need two independent confirmations: tight
                # registration to the fixed anchor AND repeat measurements
                # in the preceding frame. Do not let the reference drift.
                if not self.anchor:
                    return None
                prior, _ = previous.query(patch)
                if (fixed.max() > .004 or np.median(fixed) > .001 or
                        np.median(prior) > .001 or np.mean(prior <= .003) < .9):
                    return None
        # A disconnected return 2–4 mm from the pickup surface may be a
        # static obstacle. A coarse graph vote is not registration evidence.
        # Test the raw returns (not one convenient representative per cell).
        exact = np.bincount(labels, weights=raw > .002, minlength=len(count)) == 0
        matched = np.isin(labels, list(patches)) | exact[labels]
        # A metric graph can split off a grazing edge, even on a single
        # plane. Only recover measured fragments with independent optical
        # evidence; do not dilate the collision mask or join neighbouring
        # returns just because they are close to the TCP.
        tight = np.bincount(components, weights=dist <= .001)
        eligible = (tight >= .8*count) & (count >= 25)
        # Coarse 4 mm support may nominate but never confirm a small
        # fragment. Require foreground at pickup and continuity in the
        # current image as well as proximity to the current primary patch.
        repeated = np.zeros(len(count), bool)
        if self.anchor:
            # The pickup may not see the entire far side. Require every
            # raw return in such a strip to repeat the preceding exposure.
            prior, _ = previous.query(local, distance_upper_bound=.004)
            repeated = (count >= 8) & (np.bincount(labels, weights=~np.isfinite(prior)) == 0)
        small = (count < 25) & ((support >= 2) | (support == count) | repeated) & ~exact
        if stereo(self.eyes) and np.count_nonzero(small) <= 8:
            eligible |= small
        for label in np.flatnonzero(eligible & ~exact):
            member = labels == label
            if matched[member].all():
                continue
            patch = local[member]
            gaps = raw[member]
            unseen = patch[gaps > .002]
            if small[label] and not repeated[label] and visible.query(patch)[0].max() > .005:
                continue
            if not len(unseen) or not self._shadowed(reference.data, unseen):
                continue
            if (np.mean(gaps <= .001) >= .8 and gaps.max() <= .005 and
                    _single_core(samples, pairs[components[pairs[:, 0]] == label])):
                matched[member] = True
            elif small[label]:
                if world.adjacent_silhouette(world.points[ids[member]], world.points[ids[labels == primary]],
                                             registered=world.points[ids[raw <= .004]]):
                    matched[member] = True
        # A grazing view may sample the same facet in columns >4 mm apart.
        # Do not expand the metric graph. Only try isolated fragments after
        # establishing identity; no recovered pixel can vouch for another.
        pending = np.bincount(labels[~matched], minlength=len(count)) > 0
        eligible = pending & (count >= 3) & (support >= 2) & ((count < 25) | (tight >= .8*count))
        if stereo(self.eyes) and 0 < np.count_nonzero(eligible) <= 8:
            witness = ((labels == primary) | exact[labels]) & (raw <= .002)
            for label in np.flatnonzero(eligible):
                member = labels == label
                if raw[member].max() > .005 or raw[member].min() > .002:
                    continue
                test = member
                if count[label] >= 25:
                    # A larger disconnected patch also needs a measured
                    # occluder and tight registration of its dense core.
                    test = member & (raw > .002)
                    edges = pairs[components[pairs[:, 0]] == label]
                    if (np.mean(raw[member] <= .001) < .8 or not _single_core(samples, edges) or
                            not _masked_bridge(world, reference.data, origin, axes, (visible, cKDTree(local[member])))):
                        continue
                if not 0 < test.sum() <= 24:
                    continue
                normals = world.fringe_normals(world.points[ids[test]], world.points[ids[witness]],
                                               labels[witness] == primary)
                if normals is not None and _anchored_tangents(reference, local[test], normals @ axes):
                    matched[member] = True
        # A slanted or curved edge can split into several columns without
        # a single continuous line of pixels to the primary. Test only
        # actual new returns, each against the original (never grown)
        # anchor, conservatively pooled pre-grasp rays and fresh neighbours.
        if self.before:
            fragments = np.unique(labels[~matched & (count[labels] < 25)])
            if 0 < len(fragments) <= 8:
                for label in fragments:
                    member = labels == label
                    if self._moved_piece(world, reference, local[member], xyz[member], raw[member], witnesses):
                        matched[member] = True
        self._check_facets(world, data, graph, reference, primary, visible, xyz, raw, matched)
        return ids[matched]

    def receiver_contact(self, data, arm):
        """Optical stop for load-vs-receiver FK only. Not a servo setpoint."""
        origin, axes = tcp_frame(data, arm)
        local = (self.points_at(data)-origin) @ axes * 1000
        x, y, z = local.T
        band = (abs(x) <= 12) & (abs(z) <= 10)
        # Reobserved rays in a carried surface must not shorten the sweep
        # or bias its percentile. Keep the full collision tree unchanged.
        sides = [spatial_samples(local[band & (sign*y > 0)]) for sign in (-1, 1)]
        if min(map(len, sides)) < 3:
            return 0.
        # The rigid FK proxy cannot follow centering after first pad contact.
        # Use the same symmetric outer width as the optical pickup estimate.
        return float(np.percentile(np.abs(np.vstack(sides)[:, 1]), 98)) / 1000

    def check_environment(self, world, origin, axes):
        # An observed point may touch its support, but cannot go through the table.
        if origin[2] <= self.radius:
            heights = self.tree.data @ axes[2] + origin[2]
            idx = heights.argmin()
            if heights[idx] < -1e-6:
                xyz = origin + axes @ self.tree.data[idx]
                return reject('负载可见表面穿过桌面', 'TABLE_COLLISION',
                              collision=dict(kind='payload', parts=[self.arm+'_payload', 'table'],
                                             xyz_mm=(xyz*1000).round(2).tolist()))
        # About one fixed-camera pixel. Query only the local neighbourhood;
        # re-use both trees across all IK knots and spline midpoints.
        margin = .002
        if origin[2] > world.ceiling+self.radius+margin:
            return None
        nearby = world.tree.query_ball_point(origin, self.radius+margin, return_sorted=False)
        if not nearby:
            return None
        xyz = world.points[nearby]
        dist, which = self.tree.query((xyz-origin) @ axes, distance_upper_bound=margin)
        hits = np.flatnonzero(dist < margin)
        if len(hits) and world.support:
            local = self.tree.data[which[hits]]
            hits = hits[~world.support.separating(xyz[hits], local, origin, axes, margin)]
        if len(hits):
            idx = hits[dist[hits].argmin()]
            return reject('负载与可见障碍物冲突', 'OBSTACLE_COLLISION',
                          collision=dict(kind='payload', parts=[self.arm+'_payload', 'RGB-D'],
                                         xyz_mm=(xyz[idx]*1000).round(2).tolist()))


@dataclass(frozen=True)
class Carry:
    """Evidence from the last successful segment, never commands or a task cursor."""
    holds: tuple[Hold, ...]
    payload: Payload | None
