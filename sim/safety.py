"""Cartesian guards in metres. Contacts are also checked throughout dynamics."""
from dataclasses import dataclass
from enum import IntEnum

import mujoco as mj
import numpy as np

from shared.schemas import ActionResult

# Both arms can cross the entire handover strip in either direction.
LOW = np.array([-.32, -.40, .011])
HIGH = np.array([.32, .40, .42])
SEPARATION = .040
MIN_GAP_SQ = (SEPARATION - 1e-8)**2  # Same roundoff tolerance in planning and dynamics.
CLEARANCE = .001
LABEL = {'left': '左臂', 'right': '右臂'}


def neighbor_pairs(arm):
    """Body pairs shared by MJCF exclusions and the runtime contact guard."""
    chain = ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6')
    for i, body in enumerate(chain):
        for neighbor in chain[i+1:i+3]:
            yield f'{arm}_{body}', f'{arm}_{neighbor}'
    # The fixed flange and palm follow link6. URDF fingers 1/2 correspond
    # to links 7/8 and carry the actual pad and shank collision boxes.
    fingers = ('gripper_link1', 'gripper_link2')
    for body, neighbors in (
        ('link5', ('flange_link', 'gripper_base', *fingers)),
        ('link6', ('gripper_base', *fingers)),
        ('gripper_base', fingers),
        ('gripper_link1', ('gripper_link2',)),
    ):
        for neighbor in neighbors:
            yield f'{arm}_{body}', f'{arm}_{neighbor}'


def reject(reason, code, **details):
    return ActionResult(ok=False, code=code, message=reason, **details)


def finger_depth(model, data, arm, orientation):
    """Downward reach below TCP, including actual jaw opening and tilted shanks."""
    tcp = data.site(arm+'_tcp')
    # None denotes the measured FK pose, whose geometry is already in world axes.
    vertical = (orientation.as_matrix()[2] @ tcp.xmat.reshape(3, 3).T
                if orientation is not None else np.array([0., 0., 1.]))
    depth = 0.
    for part in ('pad1', 'pad2', 'shank1', 'shank2'):
        g = model.geom(arm+'_'+part)
        center = vertical @ (data.geom_xpos[g.id]-tcp.xpos)
        extent = abs(vertical @ data.geom_xmat[g.id].reshape(3, 3)) @ g.size
        depth = max(depth, extent-center)
    return depth


def workspace(arm, xyz, index, delta, depth):
    """Return the executable displacement and a deferred warning or hard stop."""
    start = xyz[index]
    target = start + delta
    lower = max(LOW[2], depth+CLEARANCE) if index == 2 else LOW[index]
    bound = np.clip(target, lower, HIGH[index])
    if abs(bound-target) < 1e-6:
        return delta, None
    axis = 'XYZ'[index]
    edge = '下限' if target < lower else '上限'
    info = f'{LABEL[arm]} {axis}={target*1000:.1f}mm，{edge} {bound*1000:.1f}mm'
    if (bound-start)*np.sign(delta) <= .00005:
        if index == 2 and target < lower:
            return 0., table_error(arm, target, depth)
        return 0., reject(info, 'WORKSPACE_LIMIT')
    return bound-start, ActionResult(code='LIMIT_CLAMPED', message=info+'，已钳位')


def table_error(arm, z, depth):
    return reject(f'{LABEL[arm]} Z={z*1000:.1f}mm，指部最低 {(z-depth)*1000:.1f}mm '
                  f'< 桌面安全高度 {CLEARANCE*1000:g}mm', 'TABLE_COLLISION')


def separation_error(distance):
    return reject(f'双臂间距 {distance*1000:.7g}mm < 安全距离 {SEPARATION*1000:g}mm',
                  'SELF_COLLISION', collision=dict(kind='tcp', tcp_distance_mm=round(float(distance)*1000, 3),
                                                   clearance_mm=round(float(distance-SEPARATION)*1000, 3)))


def unsafe(model, data, arm, xyz, orientation, other):
    diff = xyz-other
    if diff @ diff < MIN_GAP_SQ:
        return separation_error(np.linalg.norm(diff))
    depth = finger_depth(model, data, arm, orientation)
    if xyz[2] < depth+CLEARANCE-1e-6:
        return table_error(arm, xyz[2], depth)
    for i, value in enumerate(xyz):
        if value < LOW[i]-1e-6 or value > HIGH[i]+1e-6:
            bound = np.clip(value, LOW[i], HIGH[i])
            return reject(f'{LABEL[arm]} {"XYZ"[i]}={value*1000:.1f}mm，边界 {bound*1000:g}mm',
                          'WORKSPACE_LIMIT')
    return None


def contact_error(model, data, index):
    contact = data.contact[index]
    pair = contact.geom
    parts = [model.geom(int(g)).name or model.body(model.geom_bodyid[g]).name for g in pair]
    roots = model.body_rootid[model.geom_bodyid[pair]]
    arms = {arm: model.body(arm+'_base_link').id for arm in LABEL}
    # Robot FK only. Never expose an obstacle's simulated pose as a target.
    collision = dict(kind='geometry', parts=parts,
                     clearance_mm=round(float(contact.dist)*1000, 4),
                     normal_0_to_1=contact.frame[:3].round(6).tolist(),
                     tcp_mm={arm: (data.site(arm+'_tcp').xpos*1000).round(2).tolist()
                             for arm, root in arms.items() if root in roots})
    table = model.geom('table').id
    if table in pair:
        other = parts[1 if pair[0] == table else 0]
        return reject(f'{other} 触及桌面 Z=0mm', 'TABLE_COLLISION', collision=collision)
    if not all(root in arms.values() for root in roots):
        return reject(' 与 '.join(parts)+' 碰撞', 'OBSTACLE_COLLISION', collision=collision)
    distance = np.linalg.norm(data.site('left_tcp').xpos-data.site('right_tcp').xpos)
    collision['tcp_distance_mm'] = round(float(distance)*1000, 3)
    return reject(f'{parts[0]} 与 {parts[1]} 碰撞，双臂间距 {distance*1000:.1f}mm '
                  f'（下限 {SEPARATION*1000:g}mm）', 'SELF_COLLISION', collision=collision)


class Surface(IntEnum):
    """Trusted MJCF body.user[0]. A name, joint or catalogue entry grants nothing."""
    BLOCKED = 0
    PAD_ONLY = 1
    PAYLOAD = 2
    TABLE_SUPPORT = 3
    PAD_AND_TABLE = 4
    JOG_PAYLOAD = 5  # historical manual jog; programs still require pads


@dataclass(frozen=True)
class ContactPolicy:
    allowed: np.ndarray
    pads: dict[str, set[int]]
    targets: frozenset[int]
    payloads: frozenset[int]


def arm_geoms(model, arm):
    """Membership in the actual kinematic tree, not a name prefix."""
    root = model.body(arm+'_base_link').id
    return model.body_rootid[model.geom_bodyid] == root


def contact_policy(model):
    """Compile the driver interlocks once, separately from perception and scoring."""
    roles = model.body_user[:, 0] if model.nuser_body else np.zeros(model.nbody)
    if not np.isin(roles, list(Surface)).all():
        raise ValueError('Unknown MJCF contact role')
    roots = [model.body(a+'_base_link').id for a in LABEL]
    if not np.array_equal(model.body_rootid[roots], roots):
        raise ValueError('Cannot verify robot roots for contact roles')
    robot = np.isin(model.body_rootid, roots)
    if roles[0] or roles[robot].any():
        raise ValueError('Cannot grant a contact role to the world or a robot link')
    loose = np.isin(roles, [Surface.PAYLOAD, Surface.JOG_PAYLOAD])
    for body in np.flatnonzero(loose | (roles == Surface.TABLE_SUPPORT)):
        j = model.body_jntadr[body]
        if j < 0 or model.jnt_type[j] != mj.mjtJoint.mjJNT_FREE:
            raise ValueError('Mobile contact role requires a free joint')

    targets = loose | np.isin(roles, [Surface.PAD_ONLY, Surface.PAD_AND_TABLE])
    pads = {arm: {model.geom(arm+'_pad'+str(i)).id for i in (1, 2)} for arm in LABEL}
    geom = model.geom_bodyid
    # Loose pieces can contact supports and each other. Non-pad robot links
    # remain protected, except for the original unrestricted manual jog mode.
    env = ~robot[geom]
    allowed = loose[geom, None] & env[None, :]
    allowed[roles[geom] == Surface.JOG_PAYLOAD, :] = True
    pad_ids = [i for pair in pads.values() for i in pair]
    allowed[np.ix_(targets[geom], pad_ids)] = True
    resting = np.isin(roles[geom], [Surface.TABLE_SUPPORT, Surface.PAD_AND_TABLE])
    allowed[resting, model.geom('table').id] = True
    for arm in LABEL:
        for a, b in neighbor_pairs(arm):
            i = np.flatnonzero(geom == model.body(a).id)
            j = np.flatnonzero(geom == model.body(b).id)
            allowed[np.ix_(i, j)] = True
    return ContactPolicy(allowed | allowed.T, pads, frozenset(np.flatnonzero(targets).tolist()),
                         frozenset(np.flatnonzero(loose).tolist()))


def allowed_contacts(model):
    """Matrix-only entry point for existing offline FK callers."""
    return contact_policy(model).allowed
