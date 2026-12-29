"""Regressions for pixel-based tasks. Object poses below are fixtures/oracles only."""
from threading import Event
from types import SimpleNamespace

import mujoco as mj
import numpy as np
import pytest
from scipy import ndimage

from shared.objects import GSO_LAYOUTS
from shared.schemas import SkillResult, TidyRequest
from sim import frame_guard, skill_executor
from sim.grasp_planner import candidates, ring_profile
from sim.perception import VisionError, segment
from sim.placement_check import verify
from sim.placement_planner import choose
from tests.rua_trials import OfflineRobot
from tests.test_skills import centroid


def frames(dx=0, dy=0):
    cam = dict(K=[[-380., 0, 60], [0, 380., 50], [0, 0, 1]], T_world_cam=np.eye(4))
    y, x = np.indices((100, 120))
    shape = ((x-35)**2+(y-42)**2 < 90) | ((abs(x-42) < 5) & (abs(y-48) < 5))
    depth = np.where(shape, .57, .65)
    rgb = np.zeros((*shape.shape, 3), np.uint8)
    rgb[shape] = [153, 73, 221]
    shift = lambda a: np.roll(a, (dy, dx), axis=(0, 1))
    return [(shift(depth), cam), None, (depth, cam), (rgb, cam), (shift(rgb), cam)]


def test_bounded_registration_and_jitter():
    views = frames(2, -1)
    views[0][0][:] += np.random.default_rng(350).normal(0, .00035, (100, 120))
    assert frame_guard.register(views, (42, 42)) == (44, 41)
    views = frames()
    views[0][0][37, 42] = np.nan
    assert frame_guard.register(views, (42, 42)) == (42, 42)


@pytest.mark.parametrize('kind', ['large', 'colour', 'missing', 'depth', 'camera', 'destination'])
def test_reject_stale_or_ambiguous_pixels(kind):
    views = frames(12 if kind == 'large' else 0)
    if kind == 'colour':
        views[-1][0][:] = 0
    if kind == 'missing':
        views[0][0][30:53, 30:53] = np.nan
    if kind == 'depth':
        views[0][0][:] += .007
    if kind == 'camera':
        views[0] = (views[0][0], dict(views[0][1], T_world_cam=np.eye(4)*2))
    if kind == 'destination':
        views = frames(2, -1)
    with pytest.raises(VisionError) as caught:
        frame_guard.register(views, (42, 42), destination=kind == 'destination')
    assert caught.value.code == 'STALE_FRAME'


@pytest.mark.parametrize('unstable', [True, False])
def test_replan_only_before_motion(monkeypatch, unstable):
    calls = []
    req = TidyRequest(frame_id='test', target_uv=(42, 42), destination_uv=(94, 59))
    def plan(robot, req, cancel, views):
        calls.append('plan')
        target = frame_guard.register(views, req.target_uv)
        return [], SkillResult(grasp=dict(target_uv=target, destination_uv=req.destination_uv))
    def execute(robot, live, commands, cancel, result):
        calls.append('execute')
        return result
    monkeypatch.setattr(skill_executor, '_plan_once', plan)
    monkeypatch.setattr(skill_executor, '_execute', execute)
    updates = iter([frames(2, -1), frames() if unstable else frames(2, -1)])
    robot = SimpleNamespace(motion_token=object)
    result = skill_executor.run(robot, req, Event(), frames(), refresh=lambda: next(updates))
    assert calls == ['plan', 'plan'] + ([] if unstable else ['execute'])
    assert result.code == ('STALE_FRAME' if unstable else 'OK') and result.grasp['replans'] == 1


def test_same_support_relocation_and_no_room():
    y, x = np.mgrid[-120:121, -120:121]
    cloud = np.stack((x, y, np.where(np.maximum(abs(x), abs(y)) < 72, 6., 0.)), -1)
    cloud[(x > 12) & (x < 60) & (abs(y) < 40), 2] = 45
    payload = np.array([[180+i, j, 0.] for i in (-20, 20) for j in (-19, 19)])
    located = choose(cloud, cloud, (120, 120), payload, [180, 0])
    assert located.xyz[0] < -9 and located.xyz[2] == 6 and 0 < located.shift_mm <= 45
    cloud[(abs(x) > 15) & (abs(x) < 72), 2] = 45
    with pytest.raises(VisionError) as caught:
        choose(cloud, cloud, (120, 120), payload, [180, 0])
    assert caught.value.code == 'INVALID_DESTINATION'


def test_footprint_fit_preserves_orientation_and_unknown_borders():
    from sim.placement_planner import _fits

    rng = np.random.default_rng(382)
    for shape in ((3, 5), (7, 7), (9, 13), (17, 19)):
        kernel = rng.random(shape) > .6
        kernel[0, 0], kernel[-1, -1] = True, False
        for free in (np.ones((35, 46), bool), rng.random((37, 49)) > .03):
            # Independent discrete oracle: every True offset has to land on
            # a visible support cell, including near the edges of the image.
            expected = ndimage.binary_erosion(free, structure=kernel, border_value=0)
            assert expected.any() and not expected.all()
            np.testing.assert_array_equal(_fits(free, kernel), expected)


def test_raised_support_and_tall_unlabelled_item():
    y, x = np.mgrid[-120:121, -120:121]
    z = np.where((abs(x) < 30) & (abs(y) < 20), 155., 55.)
    obj = segment(np.stack((x, y, z), -1), (120, 120))
    assert obj.support_mm == 55
    assert candidates(obj.points, segment=obj)[0].width == pytest.approx(38, abs=1)


@pytest.mark.parametrize('radius, level', [(22, 41), (32, 60), (41, 48)])
def test_annulus_with_protrusion(radius, level):
    angle = np.linspace(0., np.pi*2, 140, endpoint=False)
    def band(r, h):
        return np.c_[r*np.cos(angle)+37, r*np.sin(angle)-5, np.full_like(angle, h)]
    cloud = np.vstack([band(radius, level), band(radius, level-15), band(radius*.65, level+24)])
    ring = ring_profile(cloud, 0.)
    assert ring.loaded and ring.radius == pytest.approx(radius) and ring.height == level
    np.testing.assert_allclose(ring.center, [37, -5], atol=.2)


@pytest.mark.parametrize('nested, occupied', [(True, False), (True, True), (False, False)])
def test_physical_container_with_contents_and_held_out_scan(monkeypatch, nested, occupied):
    # Neither an actor name nor an object pose is passed to the policy.
    robot = OfflineRobot()
    try:
        if nested:
            robot.reset('gso_semantic_sorting')
            robot._live.joint('orange_figure_free').qpos[:3] = [-.104, .065, .101]
        else:
            scene = 'gso_bimanual_handover'
            monkeypatch.setitem(GSO_LAYOUTS, scene, {'teal_bowl': ('unseen', 0., .135)})
            robot.reset(scene)
            # The handover home pose occludes the inside of the bin.
            assert robot.move_arc('right', [115, -250, 190], clearance_mm=20).ok
        if occupied:
            robot._live.joint('cocoa_free').qpos[:3] = [-.012, -.242, .052]
        mj.mj_step(robot.model, robot._live, nstep=1200)
        images, frame = robot.capture_observation(('head_overview',))
        r, g, b = images['head_overview'][0].astype(int).transpose(2, 0, 1)
        mask = (g-r > 25) & (b-r > 20) & (abs(g-b) < 55)
        labels, _ = ndimage.label(mask)
        largest = labels == np.bincount(labels.ravel())[1:].argmax()+1
        y, x = np.unravel_index(ndimage.distance_transform_edt(largest).argmax(), mask.shape)
        target = (int(x), int(y))
        floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
        dest = centroid(floor)
        if occupied:
            y, x = np.unravel_index(ndimage.distance_transform_edt(floor).argmax(), floor.shape)
            dest = (int(x), int(y))
        req = TidyRequest(frame_id=frame['frame_id'], target_uv=target, destination_uv=dest)
        views = robot.skill_views(req.frame_id)
        result = skill_executor.run(robot, req, Event(), views, refresh=lambda: robot.skill_views(req.frame_id))
        print('nested', nested, target, result.code, result.message, result.grasp)
        assert result.ok and result.grasp['protruding_load'] == nested
        after = robot.skill_views(None)
        assert verify(views, after, result.grasp['target_uv'], result.grasp['destination_uv'], loaded=nested)['confirmed']
        if nested:
            d = robot.data
            container = d.body('blue_mug')
            items = {item.id: item for item in robot.state().objects}
            assert items['blue_mug'].in_box
            if occupied:
                assert items['cocoa'].released_in_box
            assert np.linalg.norm(container.xipos[:2]-d.body('orange_figure').xipos[:2]) < .025
            assert container.xmat[8] > .95
            # Soft mesh contacts can open for one solver tick (<0.04 mm).
            # Require sustained support in every 50 ms window, and no drift,
            # rather than classifying a single 2 ms contact sample as a drop.
            supported = []
            origin = container.xipos.copy()
            for _ in range(125):
                contacts = {frozenset(d.model.geom_bodyid[pair]) for pair in d.contact.geom}
                supported.append(({container.id, d.body('orange_figure').id} in contacts,
                                  {container.id, d.body('bin').id} in contacts))
                assert np.linalg.norm(container.xipos-origin) < .0005
                mj.mj_step(d.model, d)
            assert np.asarray(supported).reshape(5, 25, 2).mean(axis=1).min() >= .70
        else:
            assert robot.state().task_success
    finally:
        robot.close()
