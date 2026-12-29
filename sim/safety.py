"""Cartesian guards in metres. Contacts are also checked throughout dynamics."""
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
    # Robot FK only. Never expose an obstacle's simulated pose as a target.
    collision = dict(kind='geometry', parts=parts,
                     clearance_mm=round(float(contact.dist)*1000, 4),
                     normal_0_to_1=contact.frame[:3].round(6).tolist(),
                     tcp_mm={arm: (data.site(arm+'_tcp').xpos*1000).round(2).tolist()
                             for arm in LABEL if any(p.startswith(arm+'_') for p in parts)})
    if 'table' in parts:
        return reject(f'{parts[1-parts.index("table")]} 触及桌面 Z=0mm', 'TABLE_COLLISION', collision=collision)
    if not all(name.startswith(('left_', 'right_')) for name in parts) or any(name.endswith('_riser') or name == 'floor' for name in parts):
        return reject(' 与 '.join(parts)+' 碰撞', 'OBSTACLE_COLLISION', collision=collision)
    distance = np.linalg.norm(data.site('left_tcp').xpos-data.site('right_tcp').xpos)
    collision['tcp_distance_mm'] = round(float(distance)*1000, 3)
    return reject(f'{parts[0]} 与 {parts[1]} 碰撞，双臂间距 {distance*1000:.1f}mm '
                  f'（下限 {SEPARATION*1000:g}mm）', 'SELF_COLLISION', collision=collision)


def allowed_contacts(model, objects=('cube',), *, pad_only=False, worksite=False, handles=()):
    """Allow task-object interactions and only the same-arm MJCF neighbors."""
    allowed = np.zeros((model.ngeom, model.ngeom), dtype=bool)
    table = model.geom('table').id
    for name in objects:
        parts = model.geom_bodyid == model.body(name).id
        if pad_only:
            # A mechanism is not a free payload: only the table and the four
            # pad surfaces can touch it. Never whitelist the chassis or rails.
            ids = [table, *(model.geom(f'{a}_pad{n}').id for a in LABEL for n in (1, 2))]
            allowed[np.ix_(parts, ids)] = allowed[np.ix_(ids, parts)] = True
        else:
            allowed[parts, :] = allowed[:, parts] = True
    if worksite:
        # Loose parts may rest on furniture and one another. Even manual
        # interaction with them is restricted to the actual fingertip pads.
        pads = {a+'_pad'+n for a in LABEL for n in ('1', '2')}
        robot = [i for i, b in enumerate(model.geom_bodyid)
                 if model.body(b).name.startswith(('left_', 'right_')) and
                 model.geom(i).name not in pads]
        items = np.isin(model.geom_bodyid, [model.body(o).id for o in objects])
        allowed[np.ix_(robot, items)] = allowed[np.ix_(items, robot)] = False
        for handle in handles:
            parts = model.geom_bodyid == handle
            ids = [model.geom(pad).id for pad in pads]
            allowed[np.ix_(parts, ids)] = allowed[np.ix_(ids, parts)] = True
    elif not pad_only:
        # The free bin may rest, slide or tip onto the table, never onto an arm.
        box = model.geom_bodyid == model.body('bin').id
        allowed[table, box] = allowed[box, table] = True
    for arm in ('left', 'right'):
        for a, b in neighbor_pairs(arm):
            i = np.flatnonzero(model.geom_bodyid == model.body(a).id)
            j = np.flatnonzero(model.geom_bodyid == model.body(b).id)
            allowed[np.ix_(i, j)] = allowed[np.ix_(j, i)] = True
    return allowed
