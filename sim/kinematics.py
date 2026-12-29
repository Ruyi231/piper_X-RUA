"""Robot-only FK scene + measured obstacle returns. No dynamic scene assets or PD steps."""
from copy import copy
from dataclasses import dataclass
from functools import lru_cache
from typing import Protocol
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial import cKDTree

from shared.feedback import GripperFeedback, Hold
from . import perception
from .ik_solver import arm_slice
from .payload import Carry, Payload, Support, pickup_indices, tcp_frame
from .safety import contact_error, neighbor_pairs, reject, unsafe
from .robot_assets import ARMS, MODEL, OUT


@dataclass(frozen=True)
class JointSample:
    positions: np.ndarray
    home: np.ndarray
    carry: Carry | None = None


class PlanningSource(GripperFeedback, Protocol):
    def sample_joints(self) -> JointSample: ...


def unverified_payload():
    return reject('夹持反馈有效，但新帧无法核实负载表面，禁止搬运或接手', 'PAYLOAD_UNVERIFIED')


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


def measured_fk(positions):
    """Only encoder positions, never the live world or any free-body state."""
    model, _ = robot_model()
    d = mj.MjData(model)
    d.qpos[:] = positions
    mj.mj_fwdPosition(model, d)
    return d


class ObservedWorld:
    """Keep measured surfaces (including wrist evidence), never fill unseen space."""
    def __init__(self, points, *, eyes=None):
        points = np.asarray(points, float)
        inside = (np.abs(points[:, :2]) < [430, 510]).all(axis=1)
        inside &= (points[:, 2] > 1.) & (points[:, 2] < 550.)
        # Fixed risers already have exact collision geometry in the robot model.
        self.payload = None
        self.support = None
        self.eyes = eyes
        self._views = ()
        self._index(points[inside] / 1000.)

    def _index(self, points):
        points.setflags(write=False)
        self.points = points
        self.tree = cKDTree(points)
        self.ceiling = points[:, 2].max(initial=0.)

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
        eyes = np.array([np.asarray(params['T_world_cam'])[:3, 3] for _, params in views[:2]])
        scene = cls(np.vstack(clouds), eyes=eyes)
        scene._views = tuple(views[:2])  # current frame only; never stored in Carry
        return scene

    def robot_occlusion(self, xyz):
        """Which predicted samples are hidden by measured robot pixels?"""
        hidden = np.zeros(len(xyz), bool)
        contradicted = np.zeros(len(xyz), bool)
        for depth, params in self._views:
            t = np.asarray(params['T_world_cam'])
            cam = (xyz-t[:3, 3]) @ t[:3, :3]
            ids = np.flatnonzero(cam[:, 2] > 0)
            uv = (cam[ids] @ np.asarray(params['K']).T)[:, :2] / cam[ids, 2:]
            u, v = np.rint(uv).astype(int).T
            valid = (u >= 0) & (v >= 0) & (u < depth.shape[1]) & (v < depth.shape[0])
            ids, u, v = ids[valid], u[valid], v[valid]
            measured = depth[v, u]
            projected = params['robot_depth_m'][v, u]
            with np.errstate(invalid='ignore'):
                hidden[ids] |= ((measured > 0) & (abs(measured-projected) <= .0005) &
                                (measured < cam[ids, 2]))
            # Another camera seeing through the predicted surface vetoes it.
            contradicted[ids] |= np.isfinite(measured) & (measured > cam[ids, 2]+.004)
        return hidden & ~contradicted

    def local_reference(self, origin):
        """Bound the pre-approach evidence to the pickup/support neighbourhood.

        The next independent close can hide a pad face. Retain neither the
        full depth images nor the plan; this is never a clearance mask.
        """
        ids = self.tree.query_ball_point(origin, .15)
        return ObservedWorld(self.points[ids]*1000, eyes=self.eyes)

    def adjacent_silhouette(self, patch, body):
        """A grazing pixel column can be >4 mm away in 3-D but not in RGB-D.

        Require the whole strip in ONE camera, next to two contiguous
        registered pixels with a continuing depth slope. A depth step to a
        second surface (or mere proximity in a merged cloud) is not a strip.
        """
        directions = np.array([[1, 0], [-1, 0], [0, 1], [0, -1],
                               [1, 1], [-1, 1], [1, -1], [-1, -1]])
        for depth, params in self._views:
            h, w = depth.shape
            t = np.asarray(params['T_world_cam'])
            k = np.asarray(params['K'])

            def pixels(xyz):
                cam = (xyz-t[:3, 3]) @ t[:3, :3]
                cam = cam[cam[:, 2] > 0]
                uv = (cam @ k.T)[:, :2]/cam[:, 2:]
                ij = np.rint(uv).astype(int)
                u, v = ij.T
                valid = ((u >= 0) & (u < w) & (v >= 0) & (v < h) &
                         (abs(uv-ij) < .01).all(axis=1))
                valid[valid] &= abs(depth[v[valid], u[valid]]-cam[valid, 2]) < .0001
                return ij[valid]

            uv = pixels(patch)
            if len(uv) != len(patch) or (uv < 2).any() or (uv >= [w-2, h-2]).any():
                continue
            accepted = np.zeros_like(depth, bool)
            columns, rows = pixels(body).T
            accepted[rows, columns] = True
            u, v = (uv[:, None, :]+directions).transpose(2, 0, 1)
            x, y = (uv[:, None, :]+2*directions).transpose(2, 0, 1)
            first = depth[v, u]-depth[uv[:, 1], uv[:, 0]][:, None]
            second = depth[y, x]-depth[v, u]
            continuous = (first*second > 0) & (abs(first) <= .006) & (abs(first-second) <= .0025)
            if (accepted[v, u] & accepted[y, x] & continuous).any(axis=1).all():
                return True
        return False

    def pickup(self, data, arm, width_mm, *, evidence=None):
        scene = copy(self)
        scene.support = Support.detect(self, data, arm)
        ids = pickup_indices(scene, data, arm, width_mm, evidence=evidence)
        if ids is None:
            return self
        origin, axes = tcp_frame(data, arm)
        eyes = None if self.eyes is None else (self.eyes-origin) @ axes
        scene.payload = Payload.bind(data, arm, self.points[ids], eyes=eyes)
        scene._index(np.delete(self.points, ids, axis=0))
        return scene

    def resume(self, data, payload):
        scene = copy(self)
        scene.support = Support.detect(self, data, payload.arm)
        ids = payload.match(scene, data)
        if ids is None:
            return self
        scene.payload = payload.refreshed(data, self.points[ids])
        scene._index(np.delete(self.points, ids, axis=0))
        return scene

    def release(self, data, arm, holds):
        if self.payload is None or arm != self.payload.arm:
            return self
        scene = copy(self)
        scene.support = None
        if holds:  # Explicit same-load transfer: re-express, don't re-segment.
            scene.payload = self.payload.rebind(data, next(iter(holds)))
        else:
            # A prediction for this plan only. Do not reapply sensor cropping.
            scene.payload = None
            scene._index(np.vstack((self.points, self.payload.points_at(data))))
        return scene

    def guard(self, model, arm, contact=None, *, pad_contacts=()):
        static = _surface_guard(model, (arm,), self.tree, contact=contact)
        load = self.payload
        if load is None:
            return static
        # A moving load can hit the stationary arm, and vice versa. The pad
        # exception applies to the load ONLY, not to the static environment.
        arms = ARMS if arm == load.arm else (arm,)
        carried = _surface_guard(model, arms, load.tree, payload=load, pad_contacts=pad_contacts)

        receiver = arm != load.arm and arm in pad_contacts
        stop = None

        def collision(d):
            nonlocal stop
            if error := static(d):
                return error
            if arm == load.arm:
                if error := load.check_environment(self, *tcp_frame(d, load.arm)):
                    return error
            elif receiver:
                # A no-hint sweep tests the entire empty stroke. Past first pad
                # contact the rigid load would have stopped closing, but the
                # static, self and table checks still cover the entire stroke.
                j = arm_slice(model, arm).stop
                if stop is None:
                    stop = min(d.qpos[j], load.receiver_contact(d, arm))
                if d.qpos[j] < stop:
                    return None
            return carried(d)
        return collision


def _box_cover(size):
    """Cover oriented boxes by circumscribing equal slabs along their longest axes."""
    axes = size.argmax(axis=1)
    longest = size.max(axis=1)
    middle = np.partition(size, 1, axis=1)[:, 1]
    count = np.clip(np.rint(longest / middle), 1, 8).astype(int)
    owner = np.repeat(np.arange(len(size)), count)
    offset = np.zeros((len(owner), 3))
    rows = np.arange(len(owner)), axes[owner]
    slab = size[owner].astype(float, copy=False)
    slab[rows] /= count[owner]
    within = np.arange(len(owner)) - (np.cumsum(count)-count)[owner]
    offset[rows] = (2*within + 1 - count[owner])*slab[rows]
    return owner, offset, np.linalg.norm(slab, axis=1) + 1e-9


def _surface_guard(model, arms, tree, *, contact=None, payload=None, pad_contacts=()):
    parts = ['link'+str(i) for i in range(1, 7)] + ['flange_link', 'gripper_base', 'shank1', 'shank2']
    if payload:
        parts += ['base_link', 'riser']
    names = [a+'_'+p for a in arms for p in parts]
    names += [a+'_'+p for a in arms if a not in pad_contacts for p in ('pad1', 'pad2')]
    ids = np.array([model.geom(name).id for name in names])
    local, size = np.split(model.geom_aabb[ids], 2, axis=1)
    size = size + .0005  # registration margin in metres
    radii = np.linalg.norm(size, axis=1) + 1e-9
    owner, offsets, reach = _box_cover(size)
    minimum, maximum = tree.mins-1e-9, tree.maxes+1e-9

    def collision(d):
        rotations = d.geom_xmat[ids].reshape(-1, 3, 3)
        centers = d.geom_xpos[ids] + np.einsum('ijk,ik->ij', rotations, local)
        if payload:
            origin, axes = tcp_frame(d, payload.arm)
            centers = (centers-origin) @ axes
            rotations = axes.T @ rotations
            half_extent = np.einsum('ijk,ik->ij', abs(rotations), size)
            overlap = (centers+half_extent >= minimum) & (centers-half_extent <= maximum)
            if not overlap.all(axis=1).any():
                return None
        # Cover each long oriented box by smaller circumspheres. Reject
        # only if every sphere is empty. A hit is NOT a collision: test
        # the original box and all its original points as before.
        probes = centers[owner] + np.einsum('ijk,ik->ij', rotations[owner], offsets)
        counts = tree.query_ball_point(probes, reach, return_length=True)
        nearby_parts = owner[counts > 0]
        if not len(nearby_parts):
            return None
        for k in np.unique(nearby_parts):
            nearby = tree.query_ball_point(centers[k], radii[k], return_sorted=False)
            if not nearby:
                continue
            xyz = tree.data[nearby]
            inside = (abs((xyz-centers[k]) @ rotations[k]) <= size[k]).all(axis=1)
            if contact is not None and names[k].endswith(('_pad1', '_pad2')):
                # A bounded exception in the source frame, not along a route.
                center, basis, extent = contact
                if basis is None:
                    inside &= np.sum((xyz-center)**2, axis=1) > extent**2
                else:
                    inside &= (abs((xyz-center) @ basis) > extent).any(axis=1)
            if inside.any():
                hit = xyz[inside.argmax()]
                if payload:
                    hit = origin + axes @ hit
                part = names[k]
                obstacle = payload.arm+'_payload' if payload else 'RGB-D'
                reason = '负载' if payload else '可见障碍物'
                return reject(f'{part} 与{reason}冲突', 'OBSTACLE_COLLISION',
                              collision=dict(kind='payload' if payload else 'observed', parts=[part, obstacle],
                                             xyz_mm=(hit*1000).round(2).tolist()))
        return None
    return collision


class Kinematics:
    """A disposable planning input. It cannot actuate, render or access the live scene."""
    def __init__(self, source: PlanningSource, views):
        sample = source.sample_joints()
        self.model, self.allowed = robot_model()
        self.home = sample.home
        self.contact_capabilities = getattr(source, 'contact_capabilities', ())
        self.initial = measured_fk(sample.positions)
        jaws = {a: source.read_jaw(a) for a in ARMS}
        self.holds = {a: Hold(a, j.opening_mm) for a, j in jaws.items() if j.supports()}
        self.loaded = set(self.holds)
        self.world = ObservedWorld.from_views(views)
        carry = sample.carry
        if carry:
            if self.loaded != {h.arm for h in carry.holds} or any(not h.valid(jaws[h.arm]) for h in carry.holds):
                raise perception.VisionError('上段夹持已丢失或开度漂移', 'GRASP_LOST')
            self.holds = {h.arm: h for h in carry.holds}
        # An anchor remains evidence for *registration*, never clearance by
        # itself. A failed match must not cause a new segmentation at the TCP.
        self.anchor = carry.payload if carry else None
        if self.anchor:
            self.world = self.world.resume(self.initial, self.anchor)
        elif len(self.loaded) == 1:
            arm, = self.loaded
            self.world = self.world.pickup(self.initial, arm, jaws[arm].opening_mm)

    @staticmethod
    def policy(arm, pads, protect):
        # Execution masks belong to the live driver, never to the FK model.
        return None

    def path_policy(self, arm, policy):
        return self.allowed

    def guard(self, arm, source=None, width=None, *, pad_contacts=()):
        if self.world.payload is not None:
            return self.world.guard(self.model, arm, pad_contacts=pad_contacts)
        if arm in self.loaded and arm in pad_contacts:
            # A standalone trajectory also needs a verified moving surface.
            return lambda _: unverified_payload()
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

    def sweep(self, d, req, fingers, other, expected, guard, cancel, minimum=None, *, unknown_load=False):
        start = d.qpos[fingers].copy()
        gap = (minimum or 0.) if req.action == 'close' else req.target_mm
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
        if expected is not None or unknown_load:
            # Without a receiver estimate, retain the open outer envelope
            # for transport, not the implausible empty-stroke endpoint.
            d.qpos[fingers] = start if unknown_load else np.array([expected, -expected])/2000
            mj.mj_fwdPosition(self.model, d)
            # The encoder target need not coincide with a uniform sweep sample.
            if guard:
                return guard(d)
