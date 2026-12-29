"""Offline tests against the unmodified robot, with no service or task API."""
from itertools import combinations
from pathlib import Path
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np
import pytest

from sim.interiors import add_interior


_MJCF = Path(__file__).resolve().parents[1] / 'assets' / 'piper_x' / 'mjcf'
_STYLES = ('kitchen', 'pantry', 'workshop')


def _studio():
    root = ET.parse(_MJCF / 'dual.xml').getroot()
    for node in root.findall('asset/*[@file]'):
        node.set('file', (_MJCF / node.get('file')).as_posix())
    return root


def test_bad_style_leaves_tree_intact():
    root = _studio()
    before = ET.tostring(root)
    with pytest.raises(ValueError, match='garage'):
        add_interior(root, 'garage')
    assert ET.tostring(root) == before


@pytest.mark.parametrize('style', _STYLES)
def test_preserves_existing_rig_and_task(style):
    root = _studio()
    world = root.find('worldbody')
    ET.SubElement(world, 'geom', name='rail_tool', size='.02', material='alloy')
    before = ET.tostring(root)
    assets = root.find('asset')
    na, nw = len(assets), len(world)
    materials = {g: g.get('material') for g in world.findall('geom')}
    add_interior(root, style)
    assert all(g.tag == 'geom' and g.get('mass') == '0' for g in world[nw:])
    assert all(a.tag in ('texture', 'material') for a in assets[na:])
    del world[nw:], assets[na:]
    for geom, old in materials.items():
        if old != geom.get('material'):
            assert geom.get('name') == 'table' or geom.get('contype') == '0'
            geom.set('material', old)
    # Everything else, including camera intrinsics, lights, shadow settings,
    # joints, robot and task objects, should be byte-for-byte the original.
    assert ET.tostring(root) == before


@pytest.fixture(scope='module')
def models():
    result = {}
    for style in (None, *_STYLES):
        root = _studio()
        if style:
            add_interior(root, style)
        result[style] = mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
    return result


def _home(model):
    data = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, data, model.key('bimanual_handover').id)
    mj.mj_forward(model, data)
    return data


@pytest.mark.parametrize('style', _STYLES)
def test_visual_only_and_bounded(models, style):
    original, model = models[None], models[style]
    assert model.nbody == original.nbody and model.nmesh == original.nmesh
    assert model.ngeom <= original.ngeom + 80
    assert model.tex_data.nbytes <= original.tex_data.nbytes + 2 * 1024**2
    table = model.geom('table')
    np.testing.assert_array_equal(table.pos, original.geom('table').pos)
    np.testing.assert_array_equal(table.size, original.geom('table').size)
    assert table.pos[2] + table.size[2] == 0
    baseline, data = _home(original), _home(model)
    for i in range(model.ngeom):
        g = model.geom(i)
        if not g.name.startswith('interior_'):
            continue
        assert not (g.bodyid[0] or g.contype[0] or g.conaffinity[0])
        # Project each local bounding box onto the world axes. Only the
        # under-slab trim may sit inside the room's central metre.
        rotation = data.geom_xmat[i].reshape(3, 3)
        center = data.geom_xpos[i] + rotation @ model.geom_aabb[i, :3]
        half = abs(rotation) @ model.geom_aabb[i, 3:]
        assert center[2] + half[2] <= -.044 + 1e-9 or max(abs(center[:2])-half[:2]) > 1, g.name
    for state in ('cam_xpos', 'cam_xmat', 'light_xpos', 'light_xdir'):
        np.testing.assert_array_equal(getattr(data, state), getattr(baseline, state))
    # Exercise the two free bodies settling on the table, not just the XML.
    mj.mj_step(original, baseline, nstep=50)
    mj.mj_step(model, data, nstep=50)
    np.testing.assert_array_equal(data.qpos, baseline.qpos)
    np.testing.assert_array_equal(data.qvel, baseline.qvel)


def test_camera_clearance_and_distinct_backgrounds(models):
    depth, backgrounds = {}, {}
    for style, model in models.items():
        data = _home(model)
        with mj.Renderer(model, height=480, width=640, max_geom=model.ngeom+32) as gl:
            gl.enable_depth_rendering()
            for camera in ('head_overview', 'table_side', 'left_wrist', 'right_wrist'):
                gl.update_scene(data, camera=camera)
                frame = gl.render()
                if style is None:
                    depth[camera] = frame
                else:
                    # Compare the entire foreground, excluding room surfaces.
                    near = depth[camera] < (1.91 if camera == 'table_side' else .90)
                    np.testing.assert_allclose(frame[near], depth[camera][near], rtol=0, atol=2e-6)
            gl.disable_depth_rendering()
            # Both crops exclude the tabletop: changing only its material fails.
            gl.update_scene(data, camera='head_overview')
            aisle = gl.render()[:68, 110:530].astype(float)
            gl.update_scene(data, camera='table_side')
            wall = gl.render()[:180, 495:].astype(float)
            backgrounds[style] = (aisle, wall)
    for first, second in combinations(backgrounds.values(), 2):
        for a, b in zip(first, second):
            assert abs(a-b).mean() > 12
