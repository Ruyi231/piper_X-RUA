"""Offline station tests: apply real forces or position controls, never move the objects by hand."""
from copy import copy

import mujoco as mj
import numpy as np
import pytest

from sim.ik_solver import ArmIK
from sim.scene_builder import DOWN, load_scene
from sim.task_stations import STATIONS, StationMonitor


@pytest.fixture(scope='module')
def models():
    return {scene: load_scene(scene) for scene in ('push_target', 'rail_slider', 'button_sequence')}


class Trial:
    def __init__(self, model):
        self.model = model
        self.data = mj.MjData(model)
        self.scene = model.key(0).name
        self.monitor = StationMonitor(self.scene, model)
        self.reset()

    def reset(self):
        mj.mj_resetDataKeyframe(self.model, self.data, self.model.key(self.scene).id)
        mj.mj_forward(self.model, self.data)
        self.monitor.update(self.data)
        assert self.monitor.progress == 0. and not self.monitor.success

    def step(self, count):
        for _ in range(count):
            mj.mj_step(self.model, self.data)
            self.monitor.update(self.data)
            assert 0. <= self.monitor.progress <= 1.
            assert self.monitor.success is (self.monitor.progress == 1.)

    def force(self, body, xyz, count):
        force = self.data.body(body).xfrc_applied
        force[:3] = xyz
        self.step(count)
        force[:] = 0


@pytest.mark.parametrize('scene', ['push_target', 'rail_slider', 'button_sequence'])
def test_station_home(models, scene):
    m = models[scene]
    assert m.nu == 16 and m.nkey == 1 and m.key(0).name == scene
    assert m.ncam == 4
    assert not {'cube', 'bin'} & {m.body(i).name for i in range(m.nbody)}
    assert {m.body(m.jnt_bodyid[j]).name for j in range(m.nu, m.njnt)} == set(STATIONS[scene])
    t = Trial(m)
    assert not t.data.ncon
    np.testing.assert_array_equal(t.data.ctrl, t.data.qpos[:m.nu])
    for arm in ('left', 'right'):
        assert t.data.site(arm+'_tcp').xpos[2] > .1
    t.step(250)
    assert not t.monitor.success
    np.testing.assert_allclose(t.data.qpos, m.key_qpos[0], atol=1e-4)
    for a, b in t.data.contact.geom:
        assert {m.geom(a).name, m.geom(b).name} == {'table', 'puck'}


def test_free_puck_must_stop_fully_inside_then_can_be_displaced(models):
    t = Trial(models['push_target'])
    assert t.model.joint('puck_joint').type[0] == mj.mjtJoint.mjJNT_FREE
    t.force('puck', (0, .48, 0), 155)
    t.step(110)
    target = t.data.body('push_target_ring').xpos[:2]
    center = t.data.body('puck').xpos[:2]
    assert np.linalg.norm(center-target) < .018 and not t.monitor.success
    t.step(120)
    assert t.monitor.success
    t.force('puck', (.48, 0, 0), 65)
    t.step(200)
    assert .018 < np.linalg.norm(center-target) < .050 and not t.monitor.success
    t.reset()


def test_dropping_puck_into_ring_is_not_a_push(models):
    t = Trial(models['push_target'])
    # Lift 20 mm, translate 150 mm in the air, then remove support.
    mass = t.model.body('puck').mass[0]
    for acceleration in (2., -2.):
        t.force('puck', (0, 0, mass*(9.81+acceleration)), 50)
    for acceleration in (3.75, -3.75):
        t.force('puck', (0, mass*acceleration, mass*9.81), 100)
    t.step(300)
    np.testing.assert_allclose(t.data.body('puck').xpos, (-.065, .075, .012), atol=.001)
    assert not t.monitor.success


def test_slider_constrained_and_reversible(models):
    t = Trial(models['rail_slider'])
    slider = t.data.body('slider')
    t.force('slider', (0, 2., 1.), 100)
    np.testing.assert_allclose(slider.xpos, (.025, .070, .033))
    t.force('slider', (-.9, 0, 0), 200)
    t.step(150)
    assert 0. < t.monitor.progress < 1.
    t.force('slider', (-.9, 0, 0), 350)
    t.step(120)
    np.testing.assert_allclose(slider.xpos, (-.103, .070, .033), atol=.001)
    assert t.monitor.success
    t.force('slider', (.9, 0, 0), 150)
    assert not t.monitor.success
    t.reset()


def test_both_presses_require_threshold_and_spring_return(models):
    t = Trial(models['button_sequence'])
    t.force('button_blue', (0, 0, -.8), 75)
    t.step(75)
    assert t.monitor.progress == 0.
    for i, button in enumerate(('button_blue', 'button_orange')):
        t.force(button, (0, 0, -2.2), 100)
        assert .008 < t.data.joint(button+'_joint').qpos[0] < .012
        assert t.monitor.progress == .5*i+.25
        t.step(75)
        assert abs(t.data.joint(button+'_joint').qpos[0]) < .0001
        assert t.monitor.progress == .5*(i+1)
    assert t.monitor.success
    t.reset()


def test_wrong_order_and_overlapping_presses_do_not_count(models):
    t = Trial(models['button_sequence'])
    for button in ('button_orange', 'button_blue'):
        t.force(button, (0, 0, -2.2), 80)
        t.step(80)
        assert not t.monitor.success
    t.reset()
    t.data.body('button_blue').xfrc_applied[2] = -2.2
    t.step(80)
    t.force('button_orange', (0, 0, -2.2), 80)
    t.data.body('button_blue').xfrc_applied[2] = 0
    t.step(150)
    assert t.monitor.progress == 0.


# Closed-jaw TCP routes in mm. IK operates on a separate reference; only
# actuator controls enter the trial. Check contacts on every physics step.
ROUTES = {
    'push_target': [('right', [(-65, -135, 100), (-65, -135, 21), (-65, 35, 21), (-65, 20, 21)])],
    'rail_slider': [('left', [(80, 70, 100), (80, 70, 42), (-69, 70, 42), (-54, 70, 42)])],
    'button_sequence': [('right', [(-45, -83, 100), (-45, -83, 65), (-45, -83, 47), (-45, -83, 75)]),
                        ('left', [(-45, 83, 100), (-45, 83, 65), (-45, 83, 47), (-45, 83, 75)])],
}


@pytest.mark.parametrize('scene', ROUTES)
def test_piper_pads_can_complete_station(models, scene):
    t = Trial(models[scene])
    m, d = t.model, t.data
    names = [m.geom(i).name for i in range(m.ngeom)]
    touched = set()

    def tick():
        t.step(1)
        for a, b in d.contact.geom:
            pair = {names[a], names[b]}
            if pair == {'puck', 'table'}:
                continue
            assert pair & {'left_pad1', 'left_pad2', 'right_pad1', 'right_pad2'}, pair
            assert pair & STATIONS[scene].keys(), pair
            touched.update(pair & STATIONS[scene].keys())

    for arm, route in ROUTES[scene]:
        ik = ArmIK(m, arm, m.key_qpos[0])
        ref = copy(d)
        jaw = ik.joints.stop
        for opening in np.linspace(.05, 0, 200):
            d.ctrl[jaw:jaw+2] = opening, -opening
            tick()
        for i, xyz in enumerate(route):
            start = ref.site(arm+'_tcp').xpos.copy()
            end = np.array(xyz)/1000
            pieces = int(np.ceil(np.linalg.norm(end-start)/.01))
            # Slow down for the contact stroke (third waypoint).
            steps = 34
            if i == 2:
                steps = 180 if scene == 'button_sequence' else 85
            for pos in np.linspace(start, end, pieces+1)[1:]:
                sol = ik.solve(ref, pos, DOWN)
                assert sol.ok
                for ctrl in np.linspace(d.ctrl[ik.joints], sol.q, steps)[1:]:
                    d.ctrl[ik.joints] = ctrl
                    tick()
            for _ in range(60):
                tick()
    for _ in range(140):
        tick()
    assert touched == STATIONS[scene].keys()
    assert t.monitor.success
    t.reset()
