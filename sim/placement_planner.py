"""Find room for a measured payload on the clicked support, in world mm."""
from dataclasses import dataclass

import numpy as np
from scipy import fft, ndimage
from scipy.spatial import ConvexHull, QhullError

from .perception import MAX_HEIGHT, MAX_SUPPORT, VisionError


@dataclass(frozen=True)
class Placement:
    xyz: np.ndarray
    uv: tuple[int, int]
    shift_mm: float
    obstacles: np.ndarray

    def release_height(self, grasp, keep_upright):
        """Account for the sweep of both jaws as they open, not just the payload."""
        offset = np.r_[grasp.xyz[:2]-grasp.center, 0.]
        if not keep_upright:
            offset = grasp.rotation.inv().apply(offset)
        tcp = self.xyz[:2]+offset[:2]
        # Project obstacles into the jaw's yaw frame. At tilt, the pad corners
        # can extend below the TCP and the shank projects further sideways.
        yaw = np.deg2rad(grasp.rpy[2]) if keep_upright else 0.
        c, s = np.cos(yaw), np.sin(yaw)
        x, y = ((self.obstacles[:, :2]-tcp) @ np.array([[c, -s], [s, c]])).T
        sweep = (abs(x) < 17) & (abs(y) < 62) & (abs(y) > grasp.width/2-4)
        if not sweep.any():
            return 0.
        return float(self.obstacles[sweep, 2].max()+16+12*np.linalg.norm(grasp.approach[:2]))


PITCH = 3.  # mm; sample support densely enough to see thin walls
SEARCH = 45.  # do not reinterpret the user's destination across a container


def _reject(reason):
    raise VisionError(reason, 'INVALID_DESTINATION')


def _footprint(xy):
    # Convex envelope retains handles and overhangs. Reflecting the kernel in
    # the correlation below is essential for asymmetric loads.
    if len(xy) < 3 or np.linalg.matrix_rank(xy-xy.mean(axis=0)) != 2:
        _reject('无法估计物体占地范围')
    try:
        hull = ConvexHull(xy).equations
    except QhullError:
        _reject('无法确定物体的外轮廓')
    n = int(np.ceil(np.abs(xy).max()/PITCH))+2
    grid = np.mgrid[-n:n+1, -n:n+1].reshape(2, -1).T*PITCH
    return np.all(grid @ hull[:, :2].T + hull[:, 2] <= 3., axis=1).reshape(2*n+1, 2*n+1)


def _fits(free, kernel):
    """All cells of the odd footprint must fit, including asymmetric edges."""
    # Same zero-padded correlation as before. Use the existing FFT backend
    # directly: loading scipy.signal during the first legacy request can
    # stall the live camera feeds. No wraparound into unobserved space.
    shape = tuple(fft.next_fast_len(n+k-1, real=True) for n, k in zip(free.shape, kernel.shape))
    spectrum = fft.rfft2(free, shape) * fft.rfft2(kernel[::-1, ::-1], shape)
    overlap = fft.irfft2(spectrum, shape)
    x, y = (k//2 for k in kernel.shape)
    return overlap[x:x+free.shape[0], y:y+free.shape[1]] > kernel.sum()-.5


def choose(head, side, uv, points, center):
    u, v = uv
    origin = head[v, u]
    patch = head[max(0,v-2):v+3, max(0,u-2):u+3]
    if not np.isfinite(patch).all() or np.ptp(patch[..., 2]) > 4:
        _reject('放置点深度不连续，请指定空旷的水平面')
    if not -2 <= origin[2] <= MAX_SUPPORT or np.linalg.norm(origin[:2]-center) < 60:
        _reject('放置点不是独立的低平面')
    kernel = _footprint(points[:, :2]-center)
    half = kernel.shape[0]//2 + int(SEARCH/PITCH)+3
    floor = np.zeros((half*2+1,)*2, bool)
    blocked = np.zeros_like(floor)
    obstacles = []
    for cloud in (head, side):
        z = cloud[..., 2] - origin[2]
        local = ((abs(cloud[..., 0]-origin[0]) < half*PITCH) &
                 (abs(cloud[..., 1]-origin[1]) < half*PITCH))
        # Elevated geometry above the load is not an occupied floor cell.
        # The full arm trajectory remains subject to the IK collision guard.
        occupied = local & (z > 3) & (z <= MAX_HEIGHT)
        obstacles.append(cloud[occupied & (z < 135)])
        on_plane = local & (abs(z) <= 2)
        if cloud is head:
            # Retain a real, visible head pixel for the final before/after check.
            ys, xs = np.nonzero(on_plane)
            visible = head[ys, xs]
        for mask, raster in ((on_plane, floor), (occupied, blocked)):
            cells = np.rint((cloud[mask, :2]-origin[:2])/PITCH).astype(int)+half
            raster[tuple(cells.T)] = True
    # Only close sampling pinholes. Unknown space is not free space.
    free = ndimage.binary_closing(floor, np.ones((3, 3))) & ~blocked
    labels, _ = ndimage.label(free)
    component = labels[half, half]
    if not component:
        _reject('指定的放置面被遮挡或占用')
    free = labels == component
    # A small flat object top is not a container floor.
    if free.sum()*PITCH**2 < max(6000., 1.2*kernel.sum()*PITCH**2):
        _reject('可见支撑面太小')
    fits = _fits(free, kernel)
    indices = np.rint((visible[:, :2]-origin[:2])/PITCH).astype(int)+half
    distance = np.linalg.norm(visible[:, :2]-origin[:2], axis=1)
    valid = (fits[tuple(indices.T)] & (distance <= SEARCH) &
             (np.linalg.norm(visible[:, :2]-center, axis=1) >= 60))
    if not valid.any():
        _reject('同一支撑面内没有容纳整个物体的可见空位')
    i = np.argmin(np.where(valid, distance, np.inf))
    return Placement(visible[i], (int(xs[i]), int(ys[i])), float(distance[i]), np.concatenate(obstacles))
