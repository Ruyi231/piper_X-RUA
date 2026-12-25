"""Offline, sampled path timing. No simulator, optimizer or planner dependency."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.interpolate import PchipInterpolator


# Simulation command budgets, not manufacturer ratings. Ruckig Community's
# intermediate-waypoint API is remote; this local clock never changes the path.
JOINT_SPEED = 3.       # rad/s
JOINT_ACCEL = 24.      # rad/s^2
JOINT_JERK = 1200.     # rad/s^3, discrete 500 Hz setpoints including rest


def _rotation_steps(rotations):
    # Vector part of q[i+1] * inverse(q[i]) in world coordinates (xyzw).
    # Pick the short arc even when consecutive quaternion signs disagree.
    q = rotations.as_quat()
    a, b = q[:-1], q[1:]
    v = a[:, 3:]*b[:, :3] - b[:, 3:]*a[:, :3] + np.cross(a[:, :3], b[:, :3])
    w = np.sum(a*b, axis=1)
    length = np.linalg.norm(v, axis=1)
    angle = 2*np.arctan2(length, np.abs(w))
    scale = np.divide(angle, length, out=np.ones_like(angle), where=length > 0)
    return v*np.copysign(scale, w)[:, None]


def _geometry(slopes, ds):
    # Use both adjacent changes of the vector slope, including direction
    # reversals. Allow half an interval of slope growth beyond the secant.
    change = np.linalg.norm(np.diff(slopes, axis=0), axis=1)
    curvature = np.r_[0., 2*change/(ds[1:]+ds[:-1]), 0.]
    bend = np.maximum(curvature[:-1], curvature[1:])
    return np.linalg.norm(slopes, axis=1) + .5*ds*bend, bend


def _joint_bounds(spline, samples, ds):
    # Each sample interval is contained in one cubic piece. The quadratic
    # derivative lies in the convex hull of its three Bezier coefficients;
    # just checking endpoint derivatives could miss an interior speed peak.
    dq = spline(samples, 1)
    left = spline(samples[:-1], 2)
    middle = dq[:-1] + .5*ds[:, None]*left
    # Use the left limit at each interval end: PCHIP is only C1 at knots.
    right = 2*(dq[1:]-middle)/ds[:, None]
    speed = np.abs(dq).max(axis=1)
    bend = np.maximum(np.abs(left), np.abs(right)).max(axis=1)
    return (np.maximum(np.maximum(speed[:-1], speed[1:]), np.abs(middle).max(axis=1)),
            bend)


def _envelope(ds, rate2, accel):
    # v[i+1]^2 <= v[i]^2 + 2*a[i]*ds[i]. Subtract the cumulative
    # allowance to turn forward reachability into a prefix minimum. The
    # reversed scan enforces braking, with both endpoints fixed at rest.
    cap = np.r_[0., np.minimum(rate2[:-1], rate2[1:]), 0.]
    # Give the physical PD loop time to settle into and out of a stop,
    # even when the first/last geometric interval is very short.
    cap[1] = min(cap[1], (2*ds[0]/.14)**2)
    cap[-2] = min(cap[-2], (2*ds[-1]/.14)**2)
    budget = 2*ds*accel
    budget[[0, -1]] *= 2/3  # endpoint ramps peak at 1.5x constant acceleration
    reach = np.r_[0., np.cumsum(budget)]
    forward = reach + np.minimum.accumulate(cap-reach)
    backward = np.minimum.accumulate((cap+reach)[::-1])[::-1] - reach
    return np.minimum(cap, np.minimum(forward, backward))


def _clock(t, cruise):
    # Evaluate the old symmetric time laws from the nearer endpoint.
    x = np.minimum(t, 1-t)
    if cruise:
        v = np.minimum(x/.2, 1.)
        u = (.2*(v**3-.5*v**4) + np.maximum(x-.2, 0.))/.8
    else:
        u = x**3 * (10 - 15*x + 6*x*x)
    return np.where(t < .5, u, 1-u)


def _sample(t, samples, speed, times):
    i = np.searchsorted(times, t, side='right') - 1
    i = np.minimum(i, len(times)-2)
    x = (t-times[i])/(times[i+1]-times[i])
    # Integrate the linear velocity exactly (linear phase interpolation
    # would jump in velocity). Endpoint quartics also start/end at zero a.
    a, b = speed[i], speed[i+1]
    fraction = x*(2*a + (b-a)*x)/(a+b)
    u = samples[i] + (samples[i+1]-samples[i])*fraction
    first, last = i == 0, i == len(times)-2
    y, z = x[first], 1-x[last]
    u[first] = samples[1]*y**3*(2-y)
    u[last] = 1 - (1-samples[-2])*z**3*(2-z)
    return u


def retime(samples, reference, rotations, spline, *, max_speed_mps, duration_s, dt, cruise) -> np.ndarray:
    """Return phase at dt, 2*dt, ... through 1, stretching to duration_s if needed.

    Pass the full sampled positions and Rotation stack (including IK midpoints)
    and the joint CubicSpline. Cartesian bounds estimate the smooth reference,
    not actual FK, gripper motion or dynamics. No jerk constraint is imposed.
    """
    s = np.asarray(samples, dtype=float)
    requested = 0. if duration_s is None else duration_s
    floor = .32 if cruise else .16
    minimum = max(floor, requested)
    if (not np.isfinite([dt, max_speed_mps, requested]).all()
            or dt <= 0 or max_speed_mps <= 0 or requested < 0):
        raise ValueError('invalid timing parameters')
    if (s.ndim != 1 or len(s) < 2 or s[0] != 0 or s[-1] != 1 or not np.all(np.diff(s) > 0)
            or np.shape(reference) != (len(s), 3) or len(rotations) != len(s)):
        raise ValueError('expected increasing phases from 0 to 1 and matching poses')
    ds = np.diff(s)
    tcp, tcp_bend = _geometry(np.diff(reference, axis=0)/ds[:, None], ds)
    angular, angular_bend = _geometry(_rotation_steps(rotations)/ds[:, None], ds)
    joint, joint_bend = _joint_bounds(spline, s, ds)

    # Split the acceleration budget between p' * s_ddot and p'' * s_dot^2.
    # Combined ceilings: 3 m/s^2 TCP, 12 rad/s^2 rotation, 24 rad/s^2 per joint.
    cost = np.maximum.reduce([tcp/max_speed_mps, angular/1.5, joint/JOINT_SPEED])
    tangent = np.maximum.reduce([tcp/1.5, angular/6., joint/(JOINT_ACCEL/2)])
    bend = np.maximum.reduce([tcp_bend/1.5, angular_bend/6., joint_bend/(JOINT_ACCEL/2)])
    if not (np.isfinite(cost).all() and np.isfinite(bend).all()):
        raise ValueError('non-finite path derivatives')

    # Conservative fallback for sparse/flat paths, ill-conditioned scans,
    # or when the old ease/cruise clock already fits the available time.
    peak, ramp = (1.25, 9.375) if cruise else (1.875, 10/np.sqrt(3.))
    legacy = max(minimum, peak*cost.max(), peak*np.sqrt(bend.max()), np.sqrt(ramp*tangent.max()))
    duration = legacy
    profile = None
    if len(s) > 2 and legacy > minimum:
        # Finite phase bounds even on completely stationary subintervals.
        rate2 = 1/np.maximum(np.maximum(cost**2, bend), (floor/peak)**2)
        v2 = _envelope(ds, rate2, 1/np.maximum(tangent, floor**2/ramp))
        if np.all(v2[1:-1] > 0):
            speed = np.sqrt(v2)
            times = np.r_[0., np.cumsum(2*ds/(speed[:-1]+speed[1:]))]
            if times[-1] < legacy and np.all(np.diff(times) > 0):
                duration = max(minimum, times[-1])
                profile = speed, times

    steps = np.ceil(duration/dt)
    if duration > 120 or steps*dt > 120:
        raise ValueError('trajectory exceeds 120 s')
    t = np.arange(1, int(steps)+1)/steps
    if profile is None:
        u = _clock(t, cruise)
    else:
        speed, times = profile
        u = _sample(t*times[-1], s, speed, times)
    u[-1] = 1.
    if u[0] <= 0 or not np.all(np.diff(u) > 0):
        raise ValueError('insufficient phase resolution')
    return u


def smooth_clock(u, dt, spline, samples, reference, rotations, tcp_speed, jaws=None, cancel=None):
    """Filter only the common time law. Check the final sampled commands at both ends."""
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(reference, axis=0), axis=1))]
    turn = np.r_[0., np.cumsum(np.linalg.norm(_rotation_steps(rotations), axis=1))]
    ticks = np.r_[0., u]
    sigma = .012/dt
    radius = min(round(3*sigma), max(0, (int(120/dt)-len(u))//2))
    if radius:
        ticks = gaussian_filter1d(np.pad(ticks, radius, mode='edge'), sigma,
                                  mode='nearest', radius=radius)
        ticks[0], ticks[-1] = 0., 1.
    base = ticks
    stretch = None
    for _ in range(6):
        if cancel is not None and cancel.is_set():
            raise InterruptedError
        if not np.all(np.diff(ticks) >= 0) or ticks[-1] != 1. or ticks[0] != 0.:
            raise ValueError('non-monotone path clock')
        v = np.diff(np.pad(spline(ticks), ((2, 2), (0, 0)), mode='edge'), axis=0)/dt
        a = np.diff(v, axis=0)/dt
        j = np.diff(a, axis=0)/dt
        ratio = max(np.max(abs(v))/JOINT_SPEED, np.sqrt(np.max(abs(a))/JOINT_ACCEL),
                    np.cbrt(np.max(abs(j))/JOINT_JERK),
                    np.max(np.diff(np.interp(ticks, samples, arc)))/(dt*tcp_speed),
                    np.max(np.diff(np.interp(ticks, samples, turn)))/(dt*1.5))
        if jaws is not None:
            ratio = max(ratio, np.max(abs(np.diff(jaws(ticks), axis=0)))/(dt*.53))
        if not np.isfinite(ratio):
            raise ValueError('non-finite control derivatives')
        if ratio <= 1+1e-9:
            return ticks[1:]
        count = int(np.ceil((len(ticks)-1)*ratio*1.01))
        if count*dt > 120:
            break
        if stretch is None:
            stretch = PchipInterpolator(np.linspace(0, 1, len(base)), base)
        ticks = stretch(np.linspace(0, 1, count+1))
        ticks[0], ticks[-1] = 0., 1.
    raise ValueError('cannot satisfy sampled speed, acceleration and jerk limits within 120 s')
