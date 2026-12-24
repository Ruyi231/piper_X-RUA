"""Camera regression: check the displayed JPEG, not just nominal XML angles."""
from io import BytesIO

import mujoco as mj
import numpy as np
from PIL import Image
import pytest

from sim.mujoco_backend import MuJoCoBimanualBackend


@pytest.fixture(scope='module')
def robot():
    driver = MuJoCoBimanualBackend()
    yield driver
    driver.close()


def test_mount_and_optics(robot):
    m, d = robot.model, robot.data
    center = (d.body('left_base_link').xpos + d.body('right_base_link').xpos) / 2
    # The optical height is specified above the worktop, not the raised flange.
    assert center[2] == pytest.approx(.15)
    center[2] = 0
    head, side = (d.cam(k) for k in ('head_overview', 'table_side'))
    np.testing.assert_allclose(head.xpos, center + [-.05, 0, .6], atol=1e-7)
    np.testing.assert_allclose(d.geom('post').xpos[:2], center[:2])
    forward, lateral = (-c.xmat.reshape(3, 3)[:, 2] for c in (head, side))
    assert 45 <= np.rad2deg(np.arcsin(-forward[2])) <= 55.001 and forward[0] < 0
    assert abs(forward @ lateral) < .22 and -.25 < lateral[2] < 0
    for name in ('post', 'bracket', 'lens', 'housing', 'post_foot'):
        g = m.geom(name).id
        assert m.geom_contype[g] == m.geom_conaffinity[g] == 0
    assert m.nlight == 3 and m.light_castshadow.tolist() == [True, False, False]
    for name in ('left_wrist', 'right_wrist'):
        cam = m.cam(name)
        np.testing.assert_allclose(cam.pos, [-.09, 0, .024])
        assert cam.fovy[0] == 64


def _project(eyes, xyz, mirror):
    # Independent finite projection using the actual GL viewport and eye frusta.
    c = eyes[0]
    vector = xyz - (c.pos + eyes[1].pos) / 2
    depth = vector @ c.forward
    assert depth > c.frustum_near
    scale = 480 / (c.frustum_top - c.frustum_bottom)
    u = 320 + scale * c.frustum_near * (vector @ np.cross(c.forward, c.up)) / depth
    v = scale * (c.frustum_top - c.frustum_near * (vector @ c.up) / depth)
    return np.array([640 - u if mirror else u, v])


@pytest.mark.parametrize('scene', ['single_pick_place', 'bimanual_handover'])
@pytest.mark.parametrize('name', ['head_overview', 'table_side'])
def test_display_projection(robot, scene, name):
    robot.reset(scene)
    frame = robot.render(name)
    eyes = robot._renderer.gl.scene.camera
    state = robot.state()
    view = state.camera_views[name]

    def project(xyz):
        return _project(eyes, np.asarray(xyz), name == 'head_overview')

    for arm in (state.left, state.right):
        p = np.array(arm.xyz_mm) / 1000
        rel = p - np.array(view.origin_mm) / 1000
        for e in np.eye(3):
            diff = project(p + .01 * e) - project(p)
            basis = np.array([view.right, view.down])
            delta = basis @ (e - rel * ((e @ view.forward) / (rel @ view.forward)))
            np.testing.assert_allclose(diff / np.linalg.norm(diff), delta / np.linalg.norm(delta), atol=2e-6)
    for point in (np.zeros(3), robot.data.body('bin').xpos, robot.data.body('cube').xpos,
                  np.array(state.left.xyz_mm)/1000, np.array(state.right.xyz_mm)/1000):
        u, v = project(point)
        assert 10 < u < 630 and 10 < v < 470
    image = np.asarray(Image.open(BytesIO(frame)), dtype=float)
    r, g, b = image.transpose(2, 0, 1)
    y, x = np.where((r > 175) & (g < 125) & (b < 68))
    assert len(x) > 150
    assert np.linalg.norm(project(robot.data.body('cube').xpos) - [x.mean(), y.mean()]) < 12
    if name == 'head_overview':
        blue = np.where((b > r + 45) & (b > g + 20))[1]
        green = np.where((g > r + 35) & (g > b + 15))[1]
        assert min(blue.size, green.size) > 80 and blue.mean() < 320 < green.mean()


def test_shadow_on_wood(robot):
    robot.reset('single_pick_place')
    lit = np.array(Image.open(BytesIO(robot.render('head_overview'))), dtype=float)
    renderer = robot._renderer
    flags = renderer.gl.scene.flags
    assert flags[mj.mjtRndFlag.mjRND_SKYBOX] and flags[mj.mjtRndFlag.mjRND_SHADOW]
    try:
        flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        raw = renderer.render(robot.data, 'head_overview')
        unshadowed = np.array(Image.open(BytesIO(raw)), dtype=float)
    finally:
        flags[mj.mjtRndFlag.mjRND_SHADOW] = True
    wood = (unshadowed[:, :, 0] > 165) & (unshadowed[:, :, 2] > 95)
    assert np.count_nonzero(wood & ((unshadowed - lit).mean(axis=2) > 38)) > 3000
