"""Rebuild the offline MJCF and low-poly visuals: python -m sim.scene_builder."""
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from shared.objects import GSO_BINS, GSO_HOMES, GSO_LAYOUTS, WORK_ITEMS
from shared.scenes import SCENES
from .ik_solver import arm_slice, solve
from .robot_assets import ARMS, MODEL, OUT, ROOT
from .safety import Surface, neighbor_pairs
from .task_stations import STATIONS, add_station
from .workcell import BASE_X, decor, studio, textures

# Cube y and bin y; the relay scene leaves (0,0) free for a table handoff.
LAYOUTS = {'single_pick_place': (.1, -.1), 'bimanual_handover': (.2, -.2)}
# Rigid risers keep vertical grasps away from the J4 stop at the far corners.
BASE_Y, RISER = .17, .15
BIN_HALF = .075
RIM = .052
CUBE = .020
HOME = {'left': (0., .1, .12), 'right': (-.12, -.25, .12)}
# TCP +Z points back toward the wrist; a vertical grasp has zero RPY.
DOWN = Rotation.identity()


GSO = ROOT.parent / 'objects' / 'gso'


def scene_variant(scene):
    """Cache key only. Both original layouts share the same compiled rig."""
    return scene if scene in GSO_LAYOUTS or scene in STATIONS or scene in WORK_ITEMS else 'classic'


def _add_scan(root, key, x, y, *, role=Surface.PAYLOAD):
    folder = GSO/key
    fragment = ET.parse(folder/'model.xml')
    for node in fragment.find('asset'):
        if 'file' in node.attrib:
            node.set('file', (folder/node.get('file')).as_posix())
        root.find('asset').append(node)
    body = fragment.find('worldbody/body')
    z = body.get('pos').split()[2]
    body.set('pos', f'{x} {y} {z}')
    body.set('user', str(role))
    root.find('worldbody').append(body)
    return z


def load_scene(scene='single_pick_place'):
    if scene in LAYOUTS:
        return mj.MjModel.from_xml_path(str(MODEL))
    # Compose only the requested objects. Keep the original robot and
    # cameras; no disabled off-table bodies or hidden substitute cubes.
    root = ET.parse(MODEL).getroot()
    assets, world = root.find('asset'), root.find('worldbody')
    world.remove(world.find("body[@name='cube']"))
    for node in assets.findall('*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    keys = root.find('keyframe')
    home = keys.find("key[@name='bimanual_handover']").get('ctrl')
    keys.clear()
    if scene in STATIONS or scene in WORK_ITEMS:
        world.remove(world.find("body[@name='bin']"))
        if scene in STATIONS:
            add_station(root, scene)
        else:
            from .furnishings import add_worksite
            from .interiors import add_interior
            add_interior(root, SCENES[scene]['environment'])
            add_worksite(root, scene, _add_scan)
        # Default key qpos inherits each mechanism's MJCF rest pose. Override
        # only the 16 robot joints using the unobstructed two-arm home.
        ET.SubElement(keys, 'key', name=scene, ctrl=home)
        model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        model.key_qpos[0, :model.nu] = model.key_ctrl[0]
    else:
        bx, by = GSO_BINS.get(scene, (0., -.2))
        qpos = [home, f'{bx} {by} 0 1 0 0 0']  # 16 actuated joints, then the free bin
        for key, (_, x, y) in GSO_LAYOUTS[scene].items():
            z = _add_scan(root, key, x, y, role=Surface.JOG_PAYLOAD)
            qpos.append(f'{x} {y} {z} 1 0 0 0')
        ET.SubElement(keys, 'key', name=scene, qpos=' '.join(qpos), ctrl=home)
        model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    targets = GSO_HOMES.get(scene)
    if scene in WORK_ITEMS:
        # Leave the two centre lanes visible for the fixed overhead camera.
        targets = {'left': (-.060, .260, .185), 'right': (-.060, -.260, .185)}
    if targets:
        d = mj.MjData(model)
        mj.mj_resetDataKeyframe(model, d, 0)
        for arm, xyz in targets.items():
            if not solve(model, d, arm, np.array(xyz), DOWN).ok:
                raise RuntimeError(f'Invalid {scene} home: {arm}')
        model.key_qpos[0] = d.qpos
        model.key_ctrl[0] = d.qpos[:model.nu]
    return model


def _surface(vertices, pitch):
    """Sample the STL surface, close sub-voxel cracks, then extract its outer shell."""
    from scipy.ndimage import binary_closing, binary_fill_holes, gaussian_filter
    from skimage.measure import marching_cubes

    lo = vertices.min(axis=0)
    span = np.ptp(vertices, axis=0)
    mask = np.zeros(np.ceil(span / pitch).astype(int) + 11, dtype=bool)
    points = (vertices - lo) / pitch + 5
    mask[tuple(np.rint(points).astype(int).T)] = True
    # Bisect longest edges until adjacent samples share a voxel or touch.
    triangles = points.reshape(-1, 3, 3)
    while len(triangles):
        edges = np.roll(triangles, -1, axis=1) - triangles
        lengths = np.einsum('ijk,ijk->ij', edges, edges)
        rows = np.flatnonzero(lengths.max(axis=1) > .85)
        i = lengths[rows].argmax(axis=1)
        a, b, c = (triangles[rows, (i + j) % 3] for j in range(3))
        mid = (a + b) * .5
        mask[tuple(np.rint(mid).astype(int).T)] = True
        triangles = np.concatenate([np.stack([a,mid,c],1), np.stack([mid,b,c],1)])
    solid = binary_fill_holes(binary_closing(mask, iterations=2))
    xyz, faces, _, _ = marching_cubes(gaussian_filter(solid.astype('f'), 1.15), .58,
                                      gradient_direction='ascent', allow_degenerate=False)
    return xyz.astype(float), faces.copy(), lo, span


def _visual(stl):
    """Keep the official mesh envelope, with a fixed triangle budget for shadow passes."""
    from fast_simplification import simplify
    limits = dict(base_link=900, link1=960, link2=1400, link3=1200, link4=820,
                  link5=760, link6=320, flange=360, gripper_base=1300,
                  gripper_link1=500, gripper_link2=500)
    vertices = np.fromfile(stl, '3f4,(3,3)f4,u2', offset=84)['f1'].reshape(-1, 3)
    pitch = .00065 if stl.stem in ('gripper_link1', 'gripper_link2', 'flange', 'link6') else .00135
    points, faces, lo, span = _surface(vertices, pitch)
    xyz, faces = simplify(points, faces, target_count=limits[stl.stem])
    xyz = (xyz - xyz.min(axis=0)) * (span / np.ptp(xyz, axis=0)) + lo
    with (OUT / (stl.stem + '.obj')).open('w', encoding='ascii') as out:
        np.savetxt(out, xyz, fmt='v %.7f %.7f %.7f')
        np.savetxt(out, faces + 1, fmt='f %d %d %d')


def _arm(root, source, arm, side):
    add = ET.SubElement
    prefix = arm + '_'
    bodies = {'world': root.find('worldbody')}
    for joint in source.findall('joint'):
        if joint.get('name') == 'gripper':  # massless mimic command, not a physical link
            continue
        name = joint.find('child').get('link')
        link = source.find(f"link[@name='{name}']")
        origin = joint.find('origin')
        pos, rpy = origin.get('xyz'), origin.get('rpy')
        if name == 'base_link':
            pos, rpy = f'{BASE_X} {side * BASE_Y} {RISER}', f'0 0 {-side * 2.35}'
            add(bodies['world'], 'geom', name=prefix+'riser', type='cylinder',
                pos=f'{BASE_X} {side * BASE_Y} {RISER/2}', size=f'.063 {RISER/2}',
                material='extrusion')
        body = add(bodies[joint.find('parent').get('link')], 'body', name=prefix+name,
                   pos=pos, euler=rpy, gravcomp='1')
        bodies[name] = body
        inertia = link.find('inertial')
        tensor = inertia.find('inertia')
        add(body, 'inertial', pos=inertia.find('origin').get('xyz'),
            mass=inertia.find('mass').get('value'),
            fullinertia=' '.join(tensor.get(k) for k in 'ixx iyy izz ixy ixz iyz'.split()))
        finger = joint.get('type') == 'prismatic'
        if joint.get('type') != 'fixed':
            jid = prefix + joint.get('name')
            lim = joint.find('limit')
            bounds = lim.get('lower') + ' ' + lim.get('upper')
            force = lim.get('effort')
            add(body, 'joint', name=jid, range=bounds, axis=joint.find('axis').get('xyz'),
                type='slide' if finger else 'hinge', armature='.015' if finger else '.045')
            add(root.find('actuator'), 'position', joint=jid, name=jid, ctrlrange=bounds,
                kp='2200' if finger else '4000', kv='18' if finger else '62',
                forcerange=f'-{force} {force}')
        stl = ROOT / 'urdf' / Path(link.find('collision/geometry/mesh').get('filename')).name
        if side == 1:
            _visual(stl)
            add(root.find('asset'), 'mesh', name=name, file=stl.stem + '.obj', inertia='convex')
        material = 'alloy' if name in ('link2', 'link3', 'link6', 'flange_link') else 'graphite'
        add(body, 'geom', type='mesh', name=prefix+name, mesh=name, material=material,
            contype='0' if finger else '1', conaffinity='0' if finger else '1')
        if finger:
            # Local -Y runs from the distal tip to the carriage. Flat pads contact
            # the free cube; the tapered shank needs a second collision primitive.
            for part, pos, size in [('pad', '0 -.010 .004', '.012 .010 .004'),
                                    ('shank', '0 -.048 .012', '.019 .028 .010')]:
                add(body, 'geom', type='box', name=prefix+part+name[-1], pos=pos, size=size,
                    rgba='0 0 0 0', friction='1.2 .01 .002', condim='4',
                    solref='.005 1', solimp='.94 .99 .001')
        if name == 'gripper_base':
            decor(body, prefix+'band', (0,0,.007), (.030,.0045), prefix+'id', 'cylinder')
            add(body, 'site', name=prefix+'tcp', pos='0 0 .128', quat='0 1 0 0',
                size='.001', rgba='0 0 0 0')
            add(body, 'camera', name=prefix+'wrist', pos='-.090 0 .024',
                xyaxes='0 1 0 .104 0 -.090', fovy='64')
    add(root.find('equality'), 'joint', joint1=prefix+'gripper_joint1',
        joint2=prefix+'gripper_joint2', polycoef='0 -1 0 0 0', solref='.003 1')
    for a, b in neighbor_pairs(arm):
        add(root.find('contact'), 'exclude', body1=a, body2=b)


def build():
    source = ET.parse(ROOT / 'urdf/piper_x_description.urdf').getroot()
    source.extend(ET.parse(ROOT / 'urdf/piper_x_with_gripper_description.xacro').getroot())
    root = ET.fromstring('''<mujoco model="Piper X pair">
      <compiler angle="radian" eulerseq="XYZ" inertiafromgeom="auto"/>
      <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"
              noslip_iterations="3" gravity="0 0 -9.81"/>
      <default><geom solref=".004 1" solimp=".95 .99 .001"/></default>
      <statistic extent="1.6" center="0 0 .18"/>
      <visual>
        <global offwidth="640" offheight="480"/>
        <quality offsamples="0" shadowsize="768" numslices="16" numstacks="8"/>
        <headlight ambient=".36 .37 .39" diffuse=".07 .07 .07" specular=".08 .08 .08"/>
        <map znear=".010" zfar="5" shadowclip=".53"/>
      </visual>
      <asset/>
      <worldbody/>
      <contact/><equality/><actuator/>
    </mujoco>''')
    OUT.mkdir(exist_ok=True)
    textures(OUT)
    studio(root)
    world = root.find('worldbody')
    add = ET.SubElement
    for arm, side in zip(ARMS, (1, -1)):
        _arm(root, source, arm, side)
    cube = add(world, 'body', name='cube', pos=f'0 .1 {CUBE}', user=str(Surface.JOG_PAYLOAD))
    add(cube, 'freejoint', name='object')
    add(cube, 'geom', name='orange', type='box', size=' '.join([str(CUBE)] * 3), material='orange',
        mass='.045', friction='.65 .003 .0001', solref='.005 .85')
    # Keep free DOFs after the 16 scalar actuator joints. MuJoCo integrates the
    # inertia of the non-overlapping plywood panels (6 mm base, 8 mm walls).
    box = add(world, 'body', name='bin', pos='0 -.1 0', user=str(Surface.TABLE_SUPPORT))
    add(box, 'freejoint', name='bin_joint')
    outer = BIN_HALF + .008
    panel = dict(type='box', material='kraft', density='550', friction='.65 .003 .0001')
    add(box, 'geom', name='floor', pos='0 0 .003', size=f'{outer} {outer} .003', **panel)
    for side in (-1, 1):
        edge = side * (BIN_HALF + .004)
        for pos, size in [(f'{edge} 0', f'.004 {outer}'), (f'0 {edge}', f'{BIN_HALF} .004')]:
            add(box, 'geom', pos=f'{pos} {(RIM+.006)/2}', size=f'{size} {(RIM-.006)/2}', **panel)
    # Store both complete reset states in the same model, so switching scenes
    # never needs to recompile the meshes or recreate the OpenGL context.
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'),
                                       assets={p.name: p.read_bytes() for p in OUT.iterdir() if p.suffix in ('.png', '.obj')})
    keys = add(root, 'keyframe')
    for scene, (cube_y, bin_y) in LAYOUTS.items():
        data = mj.MjData(model)
        data.joint('bin_joint').qpos[:3] = [0, bin_y, 0]
        data.joint('object').qpos[:3] = [0, cube_y, CUBE]
        for arm, side in zip(ARMS, (1, -1)):
            target = HOME[arm] if scene == 'single_pick_place' else (0, side*.2, .12)
            data.qpos[arm_slice(model, arm)] = [0, 1.4, -1.1, 1.32, 0, side*.65]
            data.joint(arm+'_gripper_joint1').qpos[0] = .05
            data.joint(arm+'_gripper_joint2').qpos[0] = -.05
            if not solve(model, data, arm, np.array(target), DOWN).ok:
                raise RuntimeError(f'Invalid {arm} Piper X home pose')
        # All scalar joint actuators use the same order as qpos, before the free cube.
        add(keys, 'key', name=scene, qpos=' '.join(map(str, data.qpos)),
            ctrl=' '.join(map(str, data.qpos[:model.nu])))
    ET.indent(root)
    ET.ElementTree(root).write(MODEL, encoding='utf-8')
    load_scene()


if __name__ == '__main__':
    build()

