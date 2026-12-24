"""Offline Cartesian paths -> warm-started Mink knots -> timed PD setpoints."""
from dataclasses import dataclass

import mujoco as mj
import numpy as np
from scipy.interpolate import CubicHermiteSpline, CubicSpline
from scipy.spatial.transform import Rotation, Slerp

from shared.schemas import Reachability, Waypoint
from .ik_solver import ArmIK, pose, within_tolerance
from .safety import HIGH, LOW, contact_error, reject, unsafe


@dataclass
class Plan:
    report: Reachability
    controls: np.ndarray | None = None
    goal: tuple | None = None


def ease(t):
    return t**3 * (10 - 15*t + 6*t*t)


def arc_waypoints(start, target_xyz_mm, target_rpy_deg, clearance_mm):
    """Round the two bends while retaining straight approach and departure."""
    a, b = start*1000, np.array(target_xyz_mm, dtype=float)
    z = max(a[2], b[2]) + clearance_mm
    delta = b[:2] - a[:2]
    length = np.linalg.norm(delta)
    end = Waypoint(xyz_mm=b, rpy_deg=target_rpy_deg)
    if length < 2.:
        return [end]  # practically vertical: avoid a tiny high-curvature U-turn
    radius = min(30., length/3, clearance_mm/2)
    offset = delta * radius/length
    # The two inner waypoints form a level bridge. Its ends have horizontal
    # tangents, so the curve cannot sag into an obstacle during transfer.
    points = [[*a[:2], z-radius], [*(a[:2]+offset), z],
              [*(b[:2]-offset), z], [*b[:2], z-radius]]
    return [Waypoint(xyz_mm=p) for p in points] + [end]


def _curve(start, rotation, waypoints, arc, approach=False):
    points, rotations, indices, lengths = [start], [rotation], [], [0.]
    for i, wp in enumerate(waypoints):
        p = np.array(wp.xyz_mm)/1000
        r = rotations[-1] if wp.rpy_deg is None else Rotation.from_euler('xyz', wp.rpy_deg, degrees=True)
        angle = (r * rotations[-1].inv()).magnitude()
        # Give a pure rotation nonzero parameter length; collapse duplicate poses.
        length = max(np.linalg.norm(p-points[-1]), .12*angle)
        if length < 1e-8:
            continue
        points.append(p)
        rotations.append(r)
        lengths.append(lengths[-1]+length)
        indices.append(i)
    if not indices:
        points.append(start)
        rotations.append(rotation)
        lengths.append(1e-6)
        indices.append(0)
    s = np.asarray(lengths)
    directions = np.diff(points, axis=0)/np.diff(s)[:, None]
    tangent = np.vstack([directions[0], (directions[1:]+directions[:-1])/2, directions[-1]])
    # Pure orientation segments must not introduce a positional excursion.
    for j, direction in enumerate(directions):
        if np.linalg.norm(direction) < 1e-8:
            tangent[j:j+2] = 0
    if arc:
        for j in range(1, len(tangent)-1):
            # Match straight legs and the horizontal bridge at their junctions.
            for d in directions[j-1:j+1]:
                if np.linalg.norm(d[:2]) < 1e-8 or abs(d[2]) < 1e-8:
                    tangent[j] = d
                    break
    if approach and len(directions) > 1:
        # Preserve a straight final approach, with no stop at the pregrasp.
        tangent[-2] = directions[-1]
    curve = CubicHermiteSpline(s, points, tangent)
    # A requested arc orientation evolves over the whole transfer, not just
    # the short final descent. User waypoints retain their own orientations.
    if arc:
        slerp = Slerp([0., s[-1]], Rotation.concatenate([rotation, rotations[-1]]))
    else:
        slerp = Slerp(s, Rotation.concatenate(rotations))
    samples, times, owners = [], [], []
    for j, idx in enumerate(indices):
        count = max(4, int(np.ceil((s[j+1]-s[j])/.004)))
        t = np.arange(1, 2*count+1)/(2*count)
        samples.extend(s[j] + t*(s[j+1]-s[j]))
        # Ease across SLERP junctions so angular velocity never jumps.
        times.extend(s[j] + (ease(t) if not arc and len(indices)>1 else t)*(s[j+1]-s[j]))
        owners.extend([idx]*count)
    samples = np.clip(np.r_[0., samples], 0, s[-1])
    times = np.clip(np.r_[0., times], 0, s[-1])
    if approach:
        # Reach the final orientation before entering the gripping corridor.
        times = s[-1]*ease(np.minimum(times/(s[-2] or s[-1]), 1.))
    return samples/s[-1], curve(samples), slerp(np.clip(times, 0, s[-1])), owners


def _cruise(t):
    """Integrated cubic smoothstep ramps and a constant-speed middle section."""
    ramp = .2
    x = np.minimum(t, 1-t)
    v = np.minimum(x/ramp, 1.)
    phase = (ramp*(v**3-.5*v**4) + np.maximum(x-ramp, 0.))/(1-ramp)
    return np.where(t < .5, phase, 1-phase)


def plan(data, arm, waypoints, home, allowed, cancel, *, duration_s=None, max_speed_mps=.25,
         arc=False, opening_mm=None, cruise=False):
    """Only the caller's disposable MjData and a private QP workspace are mutated."""
    model = data.model
    start, rotation = pose(data, arm)
    other = data.site('right_tcp' if arm == 'left' else 'left_tcp').xpos.copy()
    translate = all(w.rpy_deg is None for w in waypoints)
    peak_mm = peak_deg = 0.

    def fail(index, result):
        detail = result.model_dump()
        detail['message'] = f'航点 {index}: {result.message}'
        return Plan(Reachability(**detail, reachable=False, failed_waypoint_idx=index,
                                 reason=result.message, max_pos_err_mm=peak_mm, max_rot_err_deg=peak_deg))

    # Bound work before allocating the path even for arbitrary API input.
    for idx, w in enumerate(waypoints):
        xyz = np.array(w.xyz_mm)/1000
        if np.any(xyz < LOW-1e-6) or np.any(xyz > HIGH+1e-6):
            error = unsafe(model, data, arm, xyz, None, other)
            if error:
                return fail(idx, error)
    approach = opening_mm is not None
    samples, reference, orientation, owners = _curve(start, rotation, waypoints, arc, approach)
    phase, positions, rotations = samples[::2], reference[::2], orientation[::2]
    solver = ArmIK(model, arm, home)
    joints = solver.joints
    path = [data.qpos[joints].copy()]
    fingers = slice(joints.stop, joints.stop+2)
    if approach:
        initial = data.qpos[fingers].copy()
        delta = np.array([opening_mm, -opening_mm])/2000 - initial

        def jaws(progress):
            return initial + ease(np.minimum(progress/.35, 1.))[..., None]*delta

    def collision():
        if error := unsafe(model, data, arm, data.site(arm+'_tcp').xpos, None, other):
            return error
        pairs = data.contact.geom
        if len(pairs):
            safe = allowed[pairs[:, 0], pairs[:, 1]]
            if not safe.all():
                return contact_error(model, data, pairs[safe.argmin()])

    if error := collision():
        return fail(0, error)
    for j, idx in enumerate(owners, 1):
        if cancel.is_set():
            raise InterruptedError
        p, r = positions[j], rotations[j]
        if approach:
            data.qpos[fingers] = jaws(phase[j])
            mj.mj_fwdPosition(model, data)
        if error := unsafe(model, data, arm, p, r, other):
            return fail(idx, error)
        result = solver.solve(data, p, r, translate=translate, cancel=cancel, final=True)
        peak_mm, peak_deg = max(peak_mm, result.pos_err_mm), max(peak_deg, result.rot_err_deg)
        if not result.ok:
            code = 'JOINT_LIMIT' if result.limit_joints else 'IK_UNREACHABLE'
            msg = f'IK 残差 {result.pos_err_mm:.2f} mm / {result.rot_err_deg:.2f}°，触限 {", ".join(result.limit_joints) or "无"}'
            return fail(idx, reject(msg, code, pos_err_mm=result.pos_err_mm,
                                    rot_err_deg=result.rot_err_deg, limit_joints=result.limit_joints))
        if error := collision():
            return fail(idx, error)
        path.append(result.q)

    # Joint splines share the Cartesian phase. Check their midpoints too, not
    # just waypoint IK, before allowing the first live actuator command.
    spline = CubicSpline(phase, path)
    middle = spline((phase[:-1]+phase[1:])/2)
    for j, q in enumerate(middle):
        if cancel.is_set():
            raise InterruptedError
        if np.any(q < solver.low-1e-9) or np.any(q > solver.high+1e-9):
            return fail(owners[j], reject('关节插值越界', 'JOINT_LIMIT'))
        data.qpos[joints] = q
        if approach:
            data.qpos[fingers] = jaws(samples[2*j+1])
        mj.mj_fwdPosition(model, data)
        if error := collision():
            return fail(owners[j], error)
        actual, rot = pose(data, arm)
        mm = np.linalg.norm(actual - reference[2*j+1])*1000
        deg = np.rad2deg((rot*orientation[2*j+1].inv()).magnitude())
        peak_mm, peak_deg = max(peak_mm, mm), max(peak_deg, deg)
        if not within_tolerance(mm, deg, translate):
            return fail(owners[j], reject('关节插值偏离目标曲线', 'IK_UNREACHABLE', pos_err_mm=mm, rot_err_deg=deg))

    # Account for the peak derivative of the time law and local stretch of
    # the spline (including turns), joint velocity and pure rotation limits.
    ds = np.diff(samples)
    distance = np.linalg.norm(np.diff(reference, axis=0), axis=1)
    angle = (orientation[1:]*orientation[:-1].inv()).magnitude()
    peak = 1.25 if cruise else 1.875
    duration = max(.16, duration_s or 0, peak*distance.sum()/max_speed_mps,
                   peak*max(distance/ds)/max_speed_mps, peak*max(angle/ds)/1.5,
                   peak*abs(spline(samples, 1)).max()/3.)
    # Bound lateral acceleration on tight bends. This also prevents the
    # commanded velocity from reversing in one tick on short out-and-back paths.
    slopes = np.diff(reference, axis=0)/ds[:, None]
    curvature = np.linalg.norm(np.diff(slopes, axis=0), axis=1) / ((ds[1:]+ds[:-1])/2)
    duration = max(duration, peak*np.sqrt(curvature.max()/3.))
    if cruise:
        # Peak normalized rate is 1.25 instead of 1.875. Limit the ramp's
        # tangential acceleration independently of the bend constraint.
        duration = max(.32, duration, np.sqrt(9.375*max(distance/ds)/1.5))
    if approach:
        duration = max(duration, 1.875*peak*abs(delta).max()/(.35*.53))
    if duration > 120:
        return fail(owners[-1], reject('轨迹超过 120 s，请拆分任务', 'TRAJECTORY_LIMIT'))
    dt = model.opt.timestep
    steps = int(np.ceil(duration/dt))
    clock = _cruise if cruise else ease
    u = np.clip(clock(np.arange(1, steps+1)/steps), 0., 1.)
    controls = spline(u)
    bad = np.flatnonzero(np.any((controls < solver.low-1e-9) | (controls > solver.high+1e-9), axis=1))
    if len(bad):
        idx = np.searchsorted(phase[1:], u[bad[0]])
        return fail(owners[idx], reject('关节插值越界', 'JOINT_LIMIT'))
    if approach:
        controls = np.column_stack((controls, jaws(u)))
    report = Reachability(reachable=True, max_pos_err_mm=peak_mm, max_rot_err_deg=peak_deg,
                          duration_s=steps*dt)
    return Plan(report, controls, (positions[-1], rotations[-1], translate))
