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
