"""Per-arm Mink QP on private kinematics, with inclusive physical joint limits."""
from dataclasses import dataclass

import mink
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

POSITION_MM = 3.
TILT_DEG = 8.
ROTATION_DEG = 2.
DT = .01


@dataclass
class Solution:
    ok: bool
    q: np.ndarray
    pos_err_mm: float
    rot_err_deg: float
    limit_joints: tuple[str, ...]


def arm_slice(model, arm):
    start = model.joint(arm + '_joint1').qposadr[0]
    return slice(start, start + 6)


def pose(data, arm):
    tcp = data.site(arm + '_tcp')
    quat = np.empty(4)
    mj.mju_mat2Quat(quat, tcp.xmat)
    return tcp.xpos.copy(), Rotation.from_quat(quat, scalar_first=True)


def within_tolerance(mm, deg, translate):
    return mm <= POSITION_MM and deg <= (TILT_DEG if translate else ROTATION_DEG)


class TiltLimit(mink.Limit):
    """Supporting plane of the allowed rotation-error ball, updated at each QP."""

    def __init__(self, frame, degrees):
        self.frame = frame
        # Leave a tiny linearization allowance; FK still accepts the exact edge.
        self.radius = np.deg2rad(degrees - .01)

    def compute_qp_inequalities(self, configuration, dt):
        error = self.frame.compute_error(configuration)[3:]
        angle = np.linalg.norm(error)
        if angle < 1e-8:
            return mink.Constraint()
        normal = (error/angle) @ self.frame.compute_jacobian(configuration)[3:]
        return mink.Constraint(normal[None, :], np.array([self.radius-angle]))


class ArmIK:
    """One workspace per arm and serialized driver, reused across Cartesian knots."""

    def __init__(self, model, arm, home):
        self.model, self.arm = model, arm
        # Only long-lived manual solvers opt in. Cache QP seeds, never safety
        # decisions or controls; check actual FK before accepting any seed.
        self.recent = None
        self.joints = arm_slice(model, arm)
        first = model.joint(arm+'_joint1')
        self.dofs = slice(first.dofadr[0], first.dofadr[0]+6)
        self.names = [model.joint(first.id+i).name for i in range(6)]
        self.config = mink.Configuration(model, home)
        self.tcp = self.config.data.site(arm+'_tcp')
        self.frame = mink.FrameTask(arm+'_tcp', 'site', position_cost=1., orientation_cost=.2)
        # A small gain keeps the home bias from accumulating millimetres of drift.
        costs = np.zeros(model.nv)
        costs[self.dofs] = .01
        self.posture = mink.PostureTask(model, cost=costs, gain=.002)
        self.posture.set_target(home)
        self.tasks = (self.frame, self.posture, mink.DampingTask(model, cost=.003))
        self.hard = mink.ConfigurationLimit(model, gain=1.)
        self.low = self.hard.lower[self.joints]
        self.high = self.hard.upper[self.joints]
        # Reserve 0.01 rad only on this arm, never 0.01 metres on the jaws.
        self.interior = mink.ConfigurationLimit(model, gain=1.)
        self.interior.lower[self.joints] += .01
        self.interior.upper[self.joints] -= .01

    def solve(self, data, target, orientation, *, translate=False, cancel=None, final=True):
        config = self.config
        q = config.data.qpos[self.joints]
        # Independent fixed-base chains: the QP never needs to move the other arm,
        # the free cube or either jaw. Only the selected six coordinates are copied.
        q[:] = np.clip(data.qpos[self.joints], self.low, self.high)
        goal = orientation.as_matrix().ravel()
        seed_key = None
        if translate and self.recent is not None:
            if cancel is not None and cancel.is_set():
                raise InterruptedError
            # Distinguish approach directions. Bins are lookup hints only;
            # current FK and sub-mm / angular checks below decide reuse.
            start = data.site(self.arm+'_tcp').xpos
            seed_key = (final, *np.rint(start*1000), *np.rint(target*1000))
            entry = self.recent.get(seed_key) if np.linalg.norm(start-target) >= .001 else None
            if entry is not None:
                origin, old_goal, seed = entry
                if (np.max(abs(q-origin)) < .005 and np.max(abs(goal-old_goal)) < .005
                        and np.all(seed.q >= self.low) and np.all(seed.q <= self.high)):
                    q[:] = seed.q
                    config.update()
                    mm = float(np.linalg.norm(self.tcp.xpos-target)*1000)
                    cosine = (self.tcp.xmat @ goal - 1.)*.5
                    deg = float(np.rad2deg(np.arccos(np.clip(cosine, -1., 1.))))
                    if (mm <= (.05 if final else .25) and deg <= seed.rot_err_deg+.3
                            and within_tolerance(mm, deg, translate)):
                        data.qpos[self.joints] = q
                        mj.mj_fwdPosition(self.model, data)
                        return Solution(True, q.copy(), mm, deg, seed.limit_joints)
                    q[:] = np.clip(data.qpos[self.joints], self.low, self.high)
            origin = q.copy()
        config.update()
        self.frame.set_target(mink.SE3(np.concatenate((orientation.as_quat(scalar_first=True), target))))
        angle_limit = TILT_DEG if translate else ROTATION_DEG
        tilt = TiltLimit(self.frame, angle_limit)
        best_score = (True, True, np.inf)
        # A single QP is usually enough at interior knots. Refine the final TCP
        # so successive clicks do not accumulate the linearization error.
        precise = .006 if final else .25
        angular_goal = .003 if final else .05
        near_stop = np.minimum(q-self.low, self.high-q).min() <= .01
        preferred = self.hard if near_stop else self.interior
        # A long independent target (grid / keyframe) needs more linearizations.
        # In a path, resume the soft QP once this click already required tilt.
        short = np.linalg.norm(self.tcp.xpos-target) < .015
        tilted = self.tcp.xmat @ goal < 1 + 2*np.cos(np.deg2rad(.1))
        stages = [([preferred], .2 if translate else .5, 3 if short else 12),
                  ([self.hard, tilt], .035 if translate else .12, 5),
                  ([self.hard, tilt], .005 if translate else .025, 6)]
        for stage, (limits, weight, budget) in enumerate(stages):
            if not stage and short and tilted and translate:
                continue
            self.frame.set_orientation_cost(weight)
            for iteration in range(budget+1):
                if cancel is not None and cancel.is_set():
                    raise InterruptedError
                mm = np.linalg.norm(self.tcp.xpos-target)*1000
                cosine = (self.tcp.xmat @ goal - 1.)*.5
                deg = np.rad2deg(np.arccos(np.clip(cosine, -1., 1.)))
                # Never replace an in-tolerance candidate with one outside the
                # angular envelope, even if it is closer in position.
                cost = mm + .05*deg if translate else deg + .1*mm
                score = (deg > angle_limit, mm > POSITION_MM, cost)
                if score < best_score:
                    best_score, best = score, q.copy()
                    best_mm, best_deg = mm, deg
                if iteration == budget or (mm < precise and deg < angular_goal):
                    break
                if stage and iteration and mm < (.1 if final else .8) and deg <= angle_limit:
                    break
                try:
                    velocity = mink.solve_ik(config, self.tasks, DT, solver='daqp',
                                             damping=1e-7, limits=limits)
                except mink.NoSolutionFound:
                    break
                step = velocity[self.dofs] * DT
                peak = abs(step).max()
                if not np.isfinite(peak) or peak < 1e-7:
                    break
                # Bound a single linearization and remove numerical QP roundoff.
                q[:] = np.clip(q + step / max(1., peak/.25), self.low, self.high)
                config.update()
            if (best_mm < precise and best_deg < angular_goal) or (
                    stage and within_tolerance(best_mm, best_deg, translate)):
                break
            q[:] = best
            config.update()

        mm, deg = float(best_mm), float(best_deg)
        ok = within_tolerance(mm, deg, translate)
        if ok:
            data.qpos[self.joints] = best
            mj.mj_fwdPosition(self.model, data)
        stops = np.flatnonzero(np.minimum(self.high-best, best-self.low) < 1e-5)
        # Active bounds are diagnostic only. Test the actual unweighted FK residual.
        result = Solution(ok, best, mm, deg, tuple(self.names[i] for i in stops))
        if ok and seed_key is not None:
            if len(self.recent) >= 64:
                self.recent.pop(next(iter(self.recent)))
            self.recent[seed_key] = (origin, goal, result)
        return result


def solve(model, data, arm, target, orientation, *, translate=False, cancel=None):
    """One-off solver for scene generation, including models without keyframes."""
    home = model.key_qpos[0] if model.nkey else data.qpos
    return ArmIK(model, arm, home).solve(data, target, orientation, translate=translate, cancel=cancel)
