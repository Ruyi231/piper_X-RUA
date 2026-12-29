"""Pixel-level evidence on current calibrated depth images. Inputs in metres."""
import numpy as np


_NEIGHBORS = np.array([[1, 0], [-1, 0], [0, 1], [0, -1],
                       [1, 1], [-1, 1], [1, -1], [-1, -1]])


def stereo(eyes):
    """Use the same minimum baseline as active inspection, never a repeated view."""
    return (eyes is not None and len(eyes) >= 2 and np.isfinite(eyes).all()
            and np.linalg.norm(eyes[0]-eyes[1]) >= .030)


def _project(view, xyz):
    depth, params = view
    t = np.asarray(params['T_world_cam'])
    cam = (xyz-t[:3, 3]) @ t[:3, :3]
    ids = np.flatnonzero(cam[:, 2] > 0)
    uv = (cam[ids] @ np.asarray(params['K']).T)[:, :2]/cam[ids, 2:]
    ij = np.rint(uv).astype(int)
    inside = ((ij >= 0) & (ij < depth.shape[::-1])).all(axis=1)
    ids = ids[inside]
    return ids, ij[inside], cam[ids, 2], (abs(uv-ij) < .01).all(axis=1)[inside]


def _returns(view, xyz, *, exclude_robot=False):
    """Exact measured pixels, not rasterized points from another view."""
    depth, params = view
    ids, ij, z, valid = _project(view, xyz)
    u, v = ij.T
    measured = depth[v, u]
    valid &= abs(measured-z) < .0001
    if exclude_robot:
        robot = params['robot_depth_m'][v, u]
        valid &= ~(np.isfinite(robot) & (abs(measured-robot) <= .0005))
    return ids[valid], ij[valid]


def visibility(views, xyz):
    """A second camera seeing through a predicted surface vetoes occlusion."""
    hidden = np.zeros(len(xyz), bool)
    contradicted = np.zeros(len(xyz), bool)
    for view in views:
        depth, params = view
        ids, ij, z, _ = _project(view, xyz)
        u, v = ij.T
        measured = depth[v, u]
        projected = params['robot_depth_m'][v, u]
        with np.errstate(invalid='ignore'):
            hidden[ids] |= ((measured > 0) & (abs(measured-projected) <= .0005) & (measured < z))
        contradicted[ids] |= np.isfinite(measured) & (measured > z+.004)
    return hidden & ~contradicted, contradicted


def _compatible(views, patch):
    eyes = [np.asarray(params['T_world_cam'])[:3, 3] for _, params in views]
    return stereo(eyes) and not visibility(views, patch)[1].any()


def _spans_face(uv, direction, upper, lower, origin, transverse, bottom):
    """Group consecutive directed pixel edges into unbroken scanlines."""
    if len(uv) < 3:
        return False
    axis = 0 if direction[0] else 1
    order = np.lexsort((direction[axis]*uv[:, axis], uv[:, 1-axis]))
    cuts = np.flatnonzero(np.any(np.diff(uv[order], axis=0) != direction, axis=1))+1
    starts, ends = order[np.r_[0, cuts]], order[np.r_[cuts, len(order)]-1]
    through = (upper[starts, 2] >= origin[2]-1e-9) & (lower[ends, 2] <= bottom+1e-9)
    if np.count_nonzero(through) < 3:
        return False
    for points in (upper[starts[through]], lower[ends[through]]):
        x = (points-origin) @ transverse
        if np.ptp(x) < .003 or len(np.unique(np.floor((x+.012)/.0015))) < 3:
            return False
    return True


def face_crossings(views, xyz, origin, axes, offset, bottom):
    """Corroborate a sparse flat side at *native* pixel spacing (metres).

    Require continuous pixel strips from the closing axis to the lowest point.
    Neither a plane fit nor a projected footprint can supply a missing pixel.
    This predicate never returns points or modifies the collision cloud.
    """
    if len(xyz) < 3 or not stereo([np.asarray(p['T_world_cam'])[:3, 3] for _, p in views]):
        return False
    for view in views:
        depth, params = view
        ids, uv = _returns(view, xyz, exclude_robot=True)
        if len(ids) < 3:
            continue
        uv, unique = np.unique(uv, axis=0, return_index=True)
        ids = ids[unique]
        # Both returns must belong to the candidate. A positive measurement
        # below the cloud's 1 mm floor filter may witness the last crossing
        # only; do not claim the support plane or any unassigned obstacle.
        selected = np.zeros_like(depth, bool)
        selected[uv[:, 1], uv[:, 0]] = True
        ij = uv[:, None, :] + _NEIGHBORS[:4]
        rows, cols = np.nonzero(((ij >= 0) & (ij < depth.shape[::-1])).all(axis=2))
        u, v = ij[rows, cols].T
        d = depth[v, u]
        robot = params['robot_depth_m'][v, u]
        with np.errstate(invalid='ignore'):
            valid = np.isfinite(d) & (d > 0) & ~(np.isfinite(robot) & (abs(d-robot) <= .0005))
        u, v, d = u[valid], v[valid], d[valid]
        rows, cols = rows[valid], cols[valid]
        upper = xyz[ids[rows]]
        k, t = np.asarray(params['K']), np.asarray(params['T_world_cam'])
        rays = np.column_stack(((u-k[0, 2])/k[0, 0], (v-k[1, 2])/k[1, 1], np.ones(len(u))))
        lower = (rays*d[:, None]) @ t[:3, :3].T + t[:3, 3]
        local = (lower-origin) @ axes
        eligible = selected[v, u] | ((lower[:, 2] > .0001) & (lower[:, 2] <= .001))
        eligible &= (abs(local[:, 0]) <= .012) & (abs(local[:, 1]-offset) <= .00025)
        eligible &= np.linalg.norm(upper-lower, axis=1) <= .006
        eligible &= upper[:, 2] > lower[:, 2]
        keep = np.flatnonzero(eligible)
        if len(keep) < 3:
            continue
        endpoints = np.vstack((upper[keep], lower[keep]))
        contradicted = visibility(views, endpoints)[1].reshape(2, -1)
        keep = keep[~contradicted.any(axis=0)]
        for i, direction in enumerate(_NEIGHBORS[:4]):
            edges = keep[cols[keep] == i]
            if _spans_face(uv[rows[edges]], direction, upper[edges], lower[edges],
                           origin, axes[:, 0], bottom):
                return True
    return False


def freeze_ranges(views):
    """Conservative *past* first returns, for motion evidence only.

    At 640×480 this keeps two 38,400 byte tables, not the RGB-D frames.
    Each 4×4 tile includes a one pixel guard. Unknown pixels and closer
    occluders (including the robot) can only shorten the stored distance.
    """
    if not stereo([np.asarray(p['T_world_cam'])[:3, 3] for _, p in views]):
        return ()
    result = []
    for depth, params in views[:2]:
        h, w = depth.shape
        if min(h, w) < 4:
            return ()
        valid = np.where(np.isfinite(depth) & (depth > 0), depth, 0.)
        tiles = np.lib.stride_tricks.sliding_window_view(np.pad(valid, 1), (6, 6))[::4, ::4]
        ranges = np.floor(1000*np.minimum(tiles.min(axis=(2, 3)), 4.)).astype(np.uint16)
        k = np.array(params['K'], dtype=float)
        k[:2, 2] -= 1.5
        k[:2] /= 4.
        pose = np.array(params['T_world_cam'], dtype=float)
        for a in (k, pose, ranges):
            a.setflags(write=False)
        result.append((ranges, dict(K=k, T_world_cam=pose)))
    return tuple(result)


def appeared(before, xyz):
    """A ray was measured well beyond this location before pickup.

    This never establishes that a route is currently free. Reprojection
    is in the fixed camera frame, *not* in the moving TCP frame.
    """
    empty = np.zeros(len(xyz), bool)
    surface = np.zeros(len(xyz), bool)
    for view in before:
        ids, uv, z, _ = _project(view, xyz)
        u, v = uv.T
        old = view[0][v, u]
        delta = old-z*1000
        empty[ids] |= delta > 10.
        surface[ids] |= (old > 0) & (abs(delta) <= 4.)
    return empty & ~surface


def motion_supported(before, views, patch, registered):
    """Require direct, simultaneous rays, not recursively grown neighbours."""
    if (not before or not len(patch) or not appeared(before, patch).all() or
            not _compatible(views, patch)):
        return False
    for view in views:
        depth = view[0]
        _, uv = _returns(view, patch, exclude_robot=True)
        if (len(uv) != len(patch) or (uv < 2).any() or
                (uv >= np.array(depth.shape[::-1])-2).any()):
            continue
        # Each witness is an independent calibrated pixel tightly registered
        # to the original pickup surface. A duplicate cannot cast two votes.
        ids, xy = _returns(view, registered, exclude_robot=True)
        if len(ids) < 2:
            continue
        index = np.full(depth.shape, -1, np.int32)
        index[xy[:, 1], xy[:, 0]] = ids
        dx, dy = np.mgrid[-2:3, -2:3].reshape(2, -1)
        nearest = np.maximum(abs(dx), abs(dy)) == 1
        u, v = uv.T
        around = index[v[:, None]+dy, u[:, None]+dx]
        gap = np.linalg.norm(registered[around]-patch[:, None, :], axis=2)
        support = (around >= 0) & (gap <= .010) & ((dx != 0) | (dy != 0))
        if (support.sum(axis=1) >= 2).all() and support[:, nearest].any(axis=1).all():
            return True
    return False


def _registered_plane(delta, tight):
    """Find one facet at a corner. The tested pixel is NOT in the fit."""
    if len(delta) < 6:
        return None
    # A bounded 7×7 window. Pairs of measured directions nominate a
    # tangent; re-fit it from independent returns without the test point.
    i, j = np.triu_indices(len(delta), 1)
    cross = np.cross(delta[i], delta[j])
    area = np.linalg.norm(cross, axis=1)
    broad = area > 5e-6
    if not broad.any():
        return None
    normals = cross[broad]/area[broad, None]
    votes = abs(normals @ delta.T) <= .00005
    use = votes[votes.sum(axis=1).argmax()]
    if use.sum() < 6 or tight[use].sum() < 3:
        return None
    fit = delta[use]
    centre = fit.mean(axis=0)
    _, span, basis = np.linalg.svd(fit-centre, full_matrices=False)
    if span[1] < .002 or span[2] > .00005:
        return None
    return centre, basis[-1]


def _supported_rays(pixel, index, xyz, roots, tight, eye):
    """Two directions, each ending at an independently registered pixel."""
    u, v = pixel
    if index[v, u] < 0:
        return None
    patch = index[v-3:v+4, u-3:u+4]
    dy, dx = np.nonzero(patch >= 0)
    ids = patch[dy, dx]
    center = xyz[index[v, u]]
    delta = xyz[ids]-center
    fit = roots[ids] & (np.linalg.norm(delta, axis=1) <= .016)
    plane = _registered_plane(delta[fit], tight[ids[fit]])
    if plane is None:
        return None
    offset, normal = plane
    rays = xyz[ids]-eye
    # At grazing angles normal distance alone can hide a large range step.
    residual = abs((delta-offset) @ normal)
    consistent = ((residual <= .00005) &
                  (residual*np.linalg.norm(rays, axis=1) <= .0001*abs(rays @ normal)))
    surface = np.full_like(patch, -1)
    surface[dy[consistent], dx[consistent]] = ids[consistent]
    if surface[3, 3] < 0:
        return None
    x, y = _NEIGHBORS.T
    a, b = surface[3+y, 3+x], surface[3+2*y, 3+2*x]
    near = (a >= 0) & (np.linalg.norm(xyz[a]-center, axis=1) <= .006)
    far = near & (b >= 0) & (np.linalg.norm(xyz[b]-xyz[a], axis=1) <= .006)
    # A second pixel may corroborate the edge only across a real first
    # return. An intermediate return never becomes a witness by inference.
    ends = (near & roots[a]) | (far & roots[b])
    if not ((near & tight[a]) | (far & tight[b])).any():
        return None
    if ends.sum() < 2 or np.linalg.matrix_rank(_NEIGHBORS[ends]) < 2:
        return None
    return normal


def reobserved_facets(before, views, xyz, proposed, tight, roots):
    """Check a complete, newly occupied strip in one native exposure.

    Input contains only fixed-anchor neighbours. The caller nominates
    detached components together; neither order nor a new match grows
    the set of independent witnesses.
    """
    tested = proposed & ~tight
    if not before or not tested.any() or not _compatible(views, xyz[proposed]):
        return None
    if not appeared(before, xyz[proposed]).all():
        return None
    for view in views:
        depth, params = view
        ids, uv = _returns(view, xyz, exclude_robot=True)
        if proposed[ids].sum() != proposed.sum():
            continue
        pixels = uv[tested[ids]]
        if (pixels < 3).any() or (pixels >= np.array(depth.shape[::-1])-3).any():
            continue
        # Count each native ray once; repeated entries cannot vote.
        u, v = uv.T
        keys = v*depth.shape[1]+u
        single = np.bincount(keys)[keys] == 1
        if not single[proposed[ids]].all():
            continue
        # Check past first returns and other-view vetoes only where a
        # witness could actually be used, not over the full wrist image.
        window = np.zeros(depth.shape, bool)
        for x, y in pixels:
            window[y-3:y+4, x-3:x+4] = True
        keep = np.flatnonzero(single & window[v, u])
        neighbours = xyz[ids[keep]]
        keep = keep[appeared(before, neighbours) & ~visibility(views, neighbours)[1]]
        index = np.full(depth.shape, -1, np.int32)
        index[v[keep], u[keep]] = ids[keep]
        eye = np.asarray(params['T_world_cam'])[:3, 3]
        normals = []
        for pixel in pixels:
            normal = _supported_rays(pixel, index, xyz, roots, tight, eye)
            if normal is None:
                break
            normals.append(normal)
        else:
            return np.asarray(normals)
    return None


def adjacent_silhouette(views, patch, body, *, registered=None):
    """One camera must see the entire strip next to two registered pixels
    with a continuing depth slope. A step to another surface is not a strip.
    """
    # A curved silhouette may be up to two pixels wide. A marginal pixel
    # cannot establish an edge on its own: require current measured
    # continuity all the way to two primary pixels, with no depth veto.
    curved = registered is not None
    if curved and not _compatible(views, patch):
        return False
    border = 3 if curved else 2
    for view in views:
        depth = view[0]
        _, uv = _returns(view, patch, exclude_robot=curved)
        if len(uv) != len(patch) or (uv < border).any() or (uv >= np.array(depth.shape[::-1])-border).any():
            continue
        accepted = np.zeros_like(depth, bool)
        columns, rows = _returns(view, body, exclude_robot=curved)[1].T
        accepted[rows, columns] = True
        u, v = (uv[:, None, :]+_NEIGHBORS).transpose(2, 0, 1)
        x, y = (uv[:, None, :]+2*_NEIGHBORS).transpose(2, 0, 1)
        centre = depth[uv[:, 1], uv[:, 0]][:, None]
        first = depth[v, u]-centre
        second = depth[y, x]-depth[v, u]
        continuous = (first*second > 0) & (abs(first) <= .006) & (abs(first-second) <= .0025)
        confirmed = accepted[v, u] & accepted[y, x] & continuous
        if curved:
            # An isolated return bracketed by the primary patch.
            a, b = (uv[:, None, :]-_NEIGHBORS).transpose(2, 0, 1)
            opposite = centre-depth[b, a]
            confirmed |= (accepted[v, u] & accepted[b, a] & (opposite*first > 0) &
                          (abs(first) <= .010) & (abs(first-opposite) <= .0005))
            # One intermediate ray must itself register to the *fixed*
            # pickup surface. Never chain through just-recovered fragments.
            measured = np.zeros_like(depth, bool)
            columns, rows = _returns(view, registered, exclude_robot=True)[1].T
            measured[rows, columns] = True
            a, b = (uv[:, None, :]+3*_NEIGHBORS).transpose(2, 0, 1)
            third = depth[b, a]-depth[y, x]
            confirmed |= (measured[v, u] & accepted[y, x] & accepted[b, a] & continuous &
                          (second*third > 0) & (abs(second) <= .006) & (abs(second-third) <= .0025))
        if confirmed.any(axis=1).all():
            return True
    return False


def _tangent(point, pixel, index, body, primary):
    """Fit only independently registered neighbours, never the test pixel."""
    u, v = pixel
    around = index[v-2:v+3, u-2:u+3]
    ids = around[around >= 0]
    if len(ids) < 6 or primary[ids].sum() < 2:
        return None
    x, y = (pixel+_NEIGHBORS).T
    i, j = index[y, x], index[2*y-v, 2*x-u]
    # An uninterrupted pair along a ray in the image, not a plane on the
    # other side of a hole. Bound the metric reach even at grazing angles.
    valid = (i >= 0) & (j >= 0)
    if (i >= 0).sum() < 3 or not valid.any():
        return None
    a, b = body[i[valid]], body[j[valid]]
    if not ((np.linalg.norm(a-point, axis=1) <= .010) & (np.linalg.norm(b-a, axis=1) <= .010)).any():
        return None
    samples = body[ids]
    centre = samples.mean(axis=0)
    _, span, axes = np.linalg.svd(samples-centre, full_matrices=False)
    normal = axes[-1]
    # Need a resolved patch in two directions and a continuous surface;
    # even a sub-mm parallel offset is not a continuation.
    if span[1] < .002 or span[2] > .00005 or abs((point-centre) @ normal) > .00005:
        return None
    return normal


def fringe_normals(views, patch, body, primary):
    """One live view must corroborate every tested point; another may veto."""
    if not _compatible(views, patch):
        return None
    for view in views:
        depth = view[0]
        _, uv = _returns(view, patch, exclude_robot=True)
        if (len(uv) != len(patch) or (uv < 2).any() or
                (uv >= np.array(depth.shape[::-1])-2).any()):
            continue
        members, pixels = _returns(view, body, exclude_robot=True)
        index = np.full(depth.shape, -1, np.int32)
        index[pixels[:, 1], pixels[:, 0]] = members
        normals = []
        for point, pixel in zip(patch, uv):
            normal = _tangent(point, pixel, index, body, primary)
            if normal is None:
                break
            normals.append(normal)
        else:
            return np.asarray(normals)
    return None
