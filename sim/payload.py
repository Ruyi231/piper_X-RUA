"""A proposed rigid motion of measured surfaces, never a simulated attachment."""
from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from shared.feedback import Hold
from .perception import MAX_HEIGHT, MAX_SPAN
from .safety import reject


def tcp_frame(data, arm):
    site = data.site(arm+'_tcp')
    return site.xpos, site.xmat.reshape(3, 3)


def _components(count, pairs):
    graph = coo_matrix((np.ones(len(pairs), bool), tuple(pairs.T)), shape=(count, count))
    return connected_components(graph, directed=False, return_labels=True)[1]


def pickup_indices(world, data, arm, width_mm):
    """Require one compact connected surface at BOTH jaw faces, not a TCP crop.

    Index the original returns so that even a nearby unassigned point remains
    an obstacle. No object identity, mesh, segmentation label or simulated pose.
    """
    origin, axes = tcp_frame(data, arm)
    radius = .12
    ids = np.asarray(world.tree.query_ball_point(origin, radius), dtype=int)
    if len(ids) < 25:
        return None
    points = world.points[ids]*1000
    local = (points-origin*1000) @ axes
    x, y, z = local.T
    face = (abs(x) <= 12) & (abs(z) <= 11) & (abs(abs(y)-width_mm/2) <= 3)
    if min(np.count_nonzero(face & (y*sign > 0)) for sign in (-1, 1)) < 3:
        return None

    graph = _surface_graph(points)
    if graph is None:
        return None
    samples, pairs, components, labels = graph
    votes = np.bincount(labels[face])
    label = votes.argmax()
    chosen = labels == label
    # Competing components, clipped components and merged enclosures stay put.
    if (votes.sum()-votes[label] >= 3 or np.count_nonzero(components == label) < 25 or
            min(np.count_nonzero(chosen & face & (y*sign > 0)) for sign in (-1, 1)) < 3):
        return None
    # Four millimetres connects sparse silhouettes, but must not bridge two
    # well sampled bodies across a gap. Require a single dense core as well.
    edges = pairs[components[pairs[:, 0]] == label]
    delta = samples[edges[:, 0]] - samples[edges[:, 1]]
    core = _components(len(samples), edges[np.sum(delta*delta, axis=1) <= 3.25**2])
    if np.count_nonzero(np.bincount(core) >= 25) != 1:
        return None
    target = points[chosen]
    span = np.ptp(target, axis=0)
    if (np.linalg.norm(local[chosen], axis=1).max() >= radius*1000-4 or
            span.max() > MAX_SPAN or span[:2].min() > 100 or target[:, 2].max() > MAX_HEIGHT):
        return None
    # A fragmented silhouette or a surrounding lower rim may be a different
    # instance (e.g. picking a protruding object out of an enclosure). Never
    # convert an uncertain grouping into clearance for a return path.
    fragments = ((points[~chosen] >= target.min(axis=0)-4) &
                 (points[~chosen] <= target.max(axis=0)+4)).all(axis=1)
    if fragments.sum() >= 12:
        return None
    dx, dy, dz = (target-origin*1000).T
    lower = (dz < -12) & (np.hypot(dx, dy) > width_mm/2+5)
    sectors, _ = np.histogram(np.arctan2(dy[lower], dx[lower]), 12, (-np.pi, np.pi))
    if np.count_nonzero(sectors >= 3) >= 9:
        return None
    return ids[chosen]


def _surface_graph(points):
    # Bound memory with 1 mm voxels. Use a metric graph rather than joining
    # diagonally adjacent, potentially distant points in large voxels.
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


@dataclass(frozen=True)
class Payload:
    arm: str
    tree: cKDTree  # observed points in the holder's TCP frame, metres
    radius: float
    anchor: int = 0  # original samples lead the array, never grow the registration target

    def refreshed(self, data, xyz):
        original = self.points_at(data)[:self.anchor or self.tree.n]
        return Payload.bind(data, self.arm, np.vstack((original, xyz)), len(original))

    def rebind(self, data, arm):
        return Payload.bind(data, arm, self.points_at(data), self.anchor)

    @classmethod
    def bind(cls, data, arm, xyz, anchor=0):
        origin, axes = tcp_frame(data, arm)
        local = (xyz-origin) @ axes
        local.setflags(write=False)
        return cls(arm, cKDTree(local), float(np.linalg.norm(local, axis=1).max()), anchor)

    def points_at(self, data):
        origin, axes = tcp_frame(data, self.arm)
        return self.tree.data @ axes.T + origin

    def match(self, world, data):
        """Recover only fresh returns supported by the previous TCP-local surface.

        Pad occlusion can hide either side after pickup. Require substantial
        overlap in *both* directions, not arbitrary points near the wrist.
        Unmatched pixels stay in the static collision tree.
        """
        origin, axes = tcp_frame(data, self.arm)
        radius = self.radius+.024
        ids = np.asarray(world.tree.query_ball_point(origin, radius), dtype=int)
        if len(ids) < 25:
            return None
        local = (world.points[ids]-origin) @ axes
        graph = _surface_graph(local*1000)
        if graph is None:
            return None
        samples, _, components, labels = graph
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
        primary = None
        for label in candidates:
            core = components == label
            candidate = cKDTree(samples[core]/1000)
            back, _ = candidate.query(reference.data, distance_upper_bound=.004)
            if np.isfinite(back).mean() < .15:
                continue
            if primary is not None or np.median(dist[core]) > .0025 or dist[core].max() > .018:
                return None
            primary, visible = label, candidate
        if primary is None:
            return None
        # A sparse silhouette can skip a pixel. Accept a fragment only
        # with direct anchors and an unbroken narrow band along the core.
        edge_dist, _ = visible.query(samples/1000, distance_upper_bound=.005)
        adjacent = np.bincount(components, weights=np.isfinite(edge_dist)) == count
        anchored = (support == count) | ((support >= 2) & adjacent)
        if self.anchor:
            # A single marginal pixel can cross the registration threshold
            # after a handoff. Require support from the fixed anchor AND
            # full corroboration by the last measured surface in this case.
            prior, _ = self.tree.query(samples/1000, distance_upper_bound=.004)
            repeated = np.bincount(components, weights=np.isfinite(prior)) == count
            anchored |= (support > 0) & repeated & adjacent
        exact = np.bincount(components, weights=dist <= .002) == count
        matched = (labels == primary) | exact[labels] | ((count[labels] < 25) & anchored[labels])
        return ids[matched]

    def receiver_contact(self, data, arm):
        """Optical stop for load-vs-receiver FK only. Not a servo setpoint."""
        origin, axes = tcp_frame(data, arm)
        x, y, z = ((self.points_at(data)-origin) @ axes).T
        band = (abs(x) <= .012) & (abs(z) <= .010)
        if min(np.count_nonzero(band & (sign*y > 0)) for sign in (-1, 1)) < 3:
            return 0.
        # The rigid FK proxy cannot follow centering after first pad contact.
        # Use the same symmetric outer width as the optical pickup estimate.
        return float(np.percentile(np.abs(y[band]), 98))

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
        dist, _ = self.tree.query((xyz-origin) @ axes, distance_upper_bound=margin)
        idx = dist.argmin()
        if dist[idx] < margin:
            return reject('负载与可见障碍物冲突', 'OBSTACLE_COLLISION',
                          collision=dict(kind='payload', parts=[self.arm+'_payload', 'RGB-D'],
                                         xyz_mm=(xyz[idx]*1000).round(2).tolist()))


@dataclass(frozen=True)
class Carry:
    """Evidence from the last successful segment, never commands or a task cursor."""
    holds: tuple[Hold, ...]
    payload: Payload | None
