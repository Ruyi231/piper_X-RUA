"""Robot-only FK scene + measured obstacle returns. No dynamic scene assets or PD steps."""
from dataclasses import dataclass
from functools import lru_cache
from typing import Protocol
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from shared.feedback import GripperFeedback
from . import perception
from .ik_solver import arm_slice
from .jaw_feedback import minimum_gap
from .safety import contact_error, neighbor_pairs, reject, unsafe
from .scene_builder import ARMS, MODEL, OUT


@dataclass(frozen=True)
class JointSample:
    positions: np.ndarray
    home: np.ndarray


class PlanningSource(GripperFeedback, Protocol):
    def sample_joints(self) -> JointSample: ...


@lru_cache(maxsize=1)
def robot_model():
    """Only calibrated fixtures, robot chains and TCP/wrist mounts. No movable bin."""
    root = ET.parse(MODEL).getroot()
    root.remove(root.find('keyframe'))
    world = root.find('worldbody')
    for node in list(world):
        if node.tag == 'body' and node.get('name') not in {a+'_base_link' for a in ARMS}:
            world.remove(node)
    for node in root.findall('asset/*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    if m.nq != m.nu or m.nu != 16:
        raise RuntimeError('Unexpected robot joint layout')
    allowed = np.zeros((m.ngeom, m.ngeom), bool)
    for arm in ARMS:
        for a, b in neighbor_pairs(arm):
            i = np.flatnonzero(m.geom_bodyid == m.body(a).id)
            j = np.flatnonzero(m.geom_bodyid == m.body(b).id)
            allowed[np.ix_(i, j)] = allowed[np.ix_(j, i)] = True
    allowed.setflags(write=False)
    return m, allowed


class ObservedWorld:
    """Keep measured surfaces (including wrist evidence), never fill unseen space."""
    def __init__(self, points):
        points = np.asarray(points, float)
        inside = (np.abs(points[:, :2]) < [430, 510]).all(axis=1)
        inside &= (points[:, 2] > 1.) & (points[:, 2] < 550.)
        # Fixed risers already have exact collision geometry in the robot model.
        self.points = points[inside] / 1000.
        self.tree = cKDTree(self.points)
        self.ceiling = self.points[:, 2].max(initial=0.)

    @classmethod
    def from_views(cls, views):
        if not views or len(views) < 2:
            raise perception.VisionError('规划需要头、侧同步深度', 'SENSOR_ERROR')
        clouds = []
        for depth, params in views[:2]:
            mask = params.get('robot_depth_m')
            if mask is None or mask.shape != depth.shape:
                raise perception.VisionError('规划缺少同步机械臂投影', 'SENSOR_ERROR')
            depth = np.where(np.isfinite(depth) & (depth > 0), depth, np.nan)
            xyz, _ = perception.masked_cloud(depth, dict(params, arm_depth_m=mask))
            if not np.isfinite(xyz[..., 2]).any():
                raise perception.VisionError('规划缺少有效环境深度', 'SENSOR_ERROR')
            clouds.append(xyz.reshape(-1, 3))
        wrist = views[0][1].get('wrist_points_mm')
        if wrist is not None:
            clouds.append(wrist)
        return cls(np.vstack(clouds))

    def guard(self, model, arm, contact=None):
        parts = ['link'+str(i) for i in range(1, 7)] + ['flange_link', 'gripper_base', 'shank1', 'shank2']
        parts += ['pad1', 'pad2']
        ids = np.array([model.geom(arm+'_'+p).id for p in parts])
        local, size = np.split(model.geom_aabb[ids], 2, axis=1)
        size = size + .0005  # registration margin in metres
        radii = np.linalg.norm(size, axis=1)
        def collision(d):
            rotations = d.geom_xmat[ids].reshape(-1, 3, 3)
            centers = d.geom_xpos[ids] + np.einsum('ijk,ik->ij', rotations, local)
            low = centers[:, 2] - np.sum(abs(rotations[:, 2])*size, axis=1)
            for k in np.flatnonzero(low <= self.ceiling):
                nearby = self.tree.query_ball_point(centers[k], radii[k], return_sorted=False)
                if not nearby:
                    continue
                xyz = self.points[nearby]
                inside = (abs((xyz-centers[k]) @ rotations[k]) <= size[k]).all(axis=1)
                if inside.any() and contact is not None and parts[k].startswith('pad'):
                    # Exception is fixed in the *source* frame. Never mute the
                    # pads for new obstacles elsewhere along the carry path.
                    origin, axes, extent = contact
                    inside &= (abs((xyz-origin) @ axes) > extent).any(axis=1)
                if inside.any():
                    part = arm+'_'+parts[k]
                    return reject(f'{part} 与可见障碍物冲突', 'OBSTACLE_COLLISION',
                                  collision=dict(kind='observed', parts=[part, 'RGB-D'],
                                                 xyz_mm=(xyz[inside][0]*1000).round(2).tolist()))
            return None
        return collision


class Kinematics:
    """A disposable planning input. It cannot actuate, render or access the live scene."""
    def __init__(self, source: PlanningSource, views):
        sample = source.sample_joints()
        self.model, self.allowed = robot_model()
        self.home = sample.home
        self.initial = mj.MjData(self.model)
        self.initial.qpos[:] = sample.positions
        mj.mj_fwdPosition(self.model, self.initial)
        self.loaded = {a for a in ARMS if source.read_jaw(a).supports()}
        self.world = ObservedWorld.from_views(views)

    @staticmethod
    def policy(arm, pads, protect):
        # Execution masks belong to the live driver, never to the FK model.
        return None

    def path_policy(self, arm, policy):
        return self.allowed

    def metrics(self, stages):
        travel, margin = 0., None
        for stage in stages:
            if not hasattr(stage.command, 'controls'):
                continue
            path = np.vstack((stage.start, stage.command.controls[:, :6]))
            travel += float(np.abs(np.diff(path, axis=0)).sum())
            low, high = self.model.jnt_range[arm_slice(self.model, stage.arm)].T
            value = float(np.rad2deg(np.minimum(path-low, high-path).min()))
            margin = value if margin is None else min(margin, value)
        return dict(joint_travel_rad=round(travel, 4), min_joint_margin_deg=None if margin is None else round(margin, 3))

    def guard(self, arm, source=None, width=None):
        contact = None
        if source is not None:
            tcp = source.site(arm+'_tcp')
            carrying = width is None
            if carrying:
                start = arm_slice(self.model, arm).stop
                width = np.diff(source.qpos[start:start+2])[0] * -1000
            # Only the local inner pad faces / measured jaw corridor may
            # contact a grasp. Include 3 mm registration tolerance per side.
            axes = tcp.xmat.reshape(3, 3).copy()
            # A tilted pad lifting vertically sweeps along its local X. Its
            # old RGB-D returns do not move with it. Bound that extension to
            # the first 25 mm of lift, without widening the jaw gap.
            lift_x = min(.008, .025*abs(axes[2, 0])) if carrying else 0.
            contact = (tcp.xpos.copy(), axes, np.array([.015+lift_x, width/2000+.003, .025]))
        return self.world.guard(self.model, arm, contact)

    def sweep(self, d, req, fingers, other, expected, guard, cancel):
        start = d.qpos[fingers].copy()
        gap = req.target_mm if expected is None else minimum_gap(expected)
        if expected is not None and (start[0]-start[1])*1000 < expected+2:
            return reject('预张开度不足', 'GRIPPER_CLEARANCE')
        target = np.array([gap, -gap])/2000
        count = max(10, int(np.ceil(max(abs(target-start))/.001)))
        for q in np.linspace(start, target, count+1)[1:]:
            if cancel.is_set():
                raise InterruptedError
            d.qpos[fingers] = q
            mj.mj_fwdPosition(self.model, d)
            if error := unsafe(self.model, d, req.arm, d.site(req.arm+'_tcp').xpos, None, d.site(other+'_tcp').xpos):
                return error
            if d.ncon:
                a, b = d.contact.geom.T
                ok = self.allowed[a, b]
                if not ok.all():
                    return contact_error(self.model, d, int(ok.argmin()))
            # Past nominal width, static points would penetrate a load which
            # stops the real servo. Keep checking hard IK/table/self limits.
            if guard and (expected is None or (q[0]-q[1])*1000 >= expected) and (error := guard(d)):
                return error
        if expected is not None:
            # Nominal encoder prediction, not evidence of contact.
            d.qpos[fingers] = np.array([expected, -expected])/2000
            mj.mj_fwdPosition(self.model, d)
            # The encoder target need not coincide with a uniform sweep sample.
            if guard:
                return guard(d)
