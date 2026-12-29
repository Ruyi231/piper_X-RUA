"""MuJoCo-only acceptance. Add -s to display IK, contact and render measurements."""
from concurrent.futures import ThreadPoolExecutor
from copy import copy
import hashlib
from itertools import product
from io import BytesIO
import json
from threading import Event, current_thread
from time import perf_counter, sleep
from xml.etree import ElementTree as ET

import mink
import mujoco as mj
import numpy as np
from PIL import Image
import pytest
from scipy.spatial.transform import Rotation

from shared.objects import GSO_LAYOUTS
from shared.schemas import CAMERAS, GripperRequest, StepRequest
from sim.ik_solver import arm_slice, pose, solve, within_tolerance
from sim.safety import neighbor_pairs, unsafe
from sim.mujoco_backend import MuJoCoBimanualBackend
from sim.scene_builder import ARMS, GSO, LAYOUTS, ROOT
from tests.manual_sequences import actions


@pytest.fixture(scope='module')
def driver():
    b = MuJoCoBimanualBackend()
    yield b
    b.close()


@pytest.fixture
def robot(driver):
    assert driver.reset('single_pick_place').ok
    return driver


def test_assets_and_conversion(robot):
    manifest = json.loads((ROOT/'PROVENANCE.json').read_text())
    assert manifest['commit'] == '680fa925cd00db7e2628563d2edc5540963045de'
    assert manifest['license'] == 'MIT'
    for item in manifest['files']:
        assert hashlib.sha256((ROOT/item['local']).read_bytes()).hexdigest() == item['sha256']
    m = robot.model
    assert (m.nmesh, m.njnt, m.nu, m.neq, m.ncam) == (11, 18, 16, 2, 4)
    assert m.nmocap == 0
    for name in ('object', 'bin_joint'):
        joint = m.joint(name)
        assert joint.type[0] == mj.mjtJoint.mjJNT_FREE
        start = joint.dofadr[0]
        assert not m.dof_damping[start:start+6].any()
    assert m.body('cube').mass[0] == pytest.approx(.045)
    np.testing.assert_allclose(m.body('cube').inertia, .045 * .04**2 / 6)
    assert .2 < m.body('bin').mass[0] < .25 and min(m.body('bin').inertia) > 0
    assert m.opt.timestep == .002 and m.opt.noslip_iterations == 3 and m.opt.impratio == 10
    assert m.opt.integrator == mj.mjtIntegrator.mjINT_IMPLICITFAST
    np.testing.assert_allclose(m.opt.gravity, [0, 0, -9.81])
    assert np.all(m.eq_type == mj.mjtEq.mjEQ_JOINT)
    assert np.all(m.eq_data[:, 1] == -1)
    source = ET.parse(ROOT/'urdf/piper_x_description.urdf').getroot()
    source.extend(ET.parse(ROOT/'urdf/piper_x_with_gripper_description.xacro').getroot())
    for arm in ARMS:
        for link in source.findall('link[inertial]'):
            b = m.body(arm+'_'+link.get('name'))
            mass = link.find('inertial/mass')
            assert b.mass[0] == pytest.approx(float(mass.get('value')))
            inertia = link.find('inertial/inertia')
            xx, yy, zz, xy, xz, yz = (float(inertia.get('i'+k)) for k in 'xx yy zz xy xz yz'.split())
            tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
            assert np.all(b.inertia > 0) and 2*b.inertia.max() <= b.inertia.sum()
            np.testing.assert_allclose(sorted(b.inertia), np.linalg.eigvalsh(tensor), atol=1e-10)
        for joint in source.findall('joint[limit]'):
            if joint.get('name') == 'gripper':
                continue
            j = m.joint(arm+'_'+joint.get('name'))
            assert j.limited[0]
            np.testing.assert_allclose(j.axis, np.fromstring(joint.find('axis').get('xyz'), sep=' '))
            np.testing.assert_allclose(j.range, [float(joint.find('limit').get(k)) for k in ('lower', 'upper')])


@pytest.mark.parametrize('scene', LAYOUTS)
def test_forward_and_reset(robot, scene):
    assert robot.reset(scene).ok
    m, d = robot.model, robot.data
    mj.mj_forward(m, d)
    assert np.isfinite(d.qacc).all() and not d.warning.number.any()
    assert all({m.geom(a).name, m.geom(b).name} in ({'orange', 'table'}, {'floor', 'table'})
               for a, b in d.contact.geom)
    assert robot.state().scene == scene and not robot.state().in_box
    assert robot.state().object_mm == pytest.approx((0, LAYOUTS[scene][0]*1000, 20), abs=.01)
    assert set(m.camera(i).name for i in range(m.ncam)) == set(CAMERAS)
    for arm in ARMS:
        assert getattr(robot.state(), arm).rpy_deg == pytest.approx((0, 0, 0), abs=.001)
        assert m.camera(arm+'_wrist').bodyid[0] == m.body(arm+'_gripper_base').id


@pytest.mark.parametrize('arm', ARMS)
def test_random_world_6d(robot, arm):
    rng = np.random.default_rng(812)
    errors = []
    for _ in range(8):
        robot.reset('single_pick_place')
        state = getattr(robot.state(), arm)
        xyz = np.array(state.xyz_mm)
        rot = Rotation.from_euler('xyz', state.rpy_deg, degrees=True)
        for idx in rng.permutation(6):
            mode = 'translate' if idx < 3 else 'rotate'
            delta = rng.uniform(-20, 20) if idx < 3 else rng.uniform(-4, 4)
            vector = np.eye(3)[idx % 3] * delta
            if idx < 3:
                xyz += vector
            else:
                rot = Rotation.from_rotvec(np.deg2rad(vector)) * rot
            result = robot.step(StepRequest(arm=arm, mode=mode, axis='xyz'[idx % 3], delta=delta), Event())
            assert result.ok, result
            actual = getattr(robot.state(), arm)
            measured = Rotation.from_euler('xyz', actual.rpy_deg, degrees=True)
            errors.append((np.linalg.norm(xyz-actual.xyz_mm), np.rad2deg((rot*measured.inv()).magnitude())))
    maxima = np.max(errors, axis=0)
    print(f'{arm}: n={len(errors)} max mm/deg={maxima}')
    assert np.all(maxima < [2, 2])


def _move(robot, axis, delta, mode='translate', arm='left'):
    return robot.step(StepRequest(arm=arm, mode=mode, axis=axis, delta=delta), Event())


def test_contact_filters_match_model(robot):
    m = robot.model
    exclusions = ET.parse(ROOT/'mjcf/dual.xml').findall('contact/exclude')
    pairs = {(e.get('body1'), e.get('body2')) for e in exclusions}
    assert pairs == {pair for arm in ARMS for pair in neighbor_pairs(arm)}
    assert len(pairs) == m.nexclude
    for arm in ARMS:
        chain = ['base_link', *(f'link{i}' for i in range(1, 7))]
        for i, name in enumerate(chain):
            for other in chain[i+1:i+3]:
                assert (arm+'_'+name, arm+'_'+other) in pairs
        for wrist, finger in product(('link5', 'link6'), ('gripper_link1', 'gripper_link2')):
            assert (arm+'_'+wrist, arm+'_'+finger) in pairs
        assert (arm+'_gripper_link1', arm+'_gripper_link2') in pairs
        assert (arm+'_link3', arm+'_link6') not in pairs
    # Check every arm geom, including the pads/shanks rather than just meshes.
    bodies = [m.body(i).name for i in m.geom_bodyid]
    for i, a in enumerate(bodies):
        if not a.startswith(('left_', 'right_')):
            continue
        for j, b in enumerate(bodies):
            if b.startswith(('left_', 'right_')):
                expected = (a, b) in pairs or (b, a) in pairs
                assert robot._allowed[i, j] == expected, (a, b)
                if expected:
                    assert a.split('_')[0] == b.split('_')[0]


@pytest.mark.parametrize('arm', ARMS)
def test_folded_wrist_overlapping_hulls_are_not_contacts(robot, arm):
    m, d = robot.model, copy(robot.data)
    d.joint(arm+'_joint5').qpos[0] = np.deg2rad(85)
    mj.mj_forward(m, d)
    a, b = (m.geom(arm+suffix).id for suffix in ('_link4', '_link6'))
    assert mj.mj_geomDistance(m, d, a, b, .01, None) < 0
    assert all(set(pair) != {a, b} for pair in d.contact.geom)
    assert robot._allowed[a, b] and robot._allowed[b, a]


def test_tcp_separation_boundary(robot):
    xyz = robot.data.site('left_tcp').xpos
    for gap in (40, 45, 60):
        other = xyz - [0, gap/1000, 0]
        assert unsafe(robot.model, robot.data, 'left', xyz, None, other) is None
    error = unsafe(robot.model, robot.data, 'left', xyz, None, xyz-[0, .03999, 0])
    assert error.code == 'SELF_COLLISION' and '39.99mm' in error.message and '40mm' in error.message


def _assert_held(robot, before, ctrl):
    # Gravity and residual servo settling continue even during a rejected request.
    np.testing.assert_array_equal(robot.data.ctrl, ctrl)
    after = robot.state()
    for arm in ARMS:
        a, b = getattr(after, arm), getattr(before, arm)
        assert a.xyz_mm == pytest.approx(b.xyz_mm, abs=.1)
        assert a.rpy_deg == pytest.approx(b.rpy_deg, abs=.05)
        assert a.jaw_mm == pytest.approx(b.jaw_mm, abs=.01)


def test_safety_is_atomic(robot):
    home, ctrl = robot.state(), robot.data.ctrl
    assert _move(robot, 'x', -101).code == 'STEP_LIMIT'
    assert _move(robot, 'z', 15.1, 'rotate').code == 'STEP_LIMIT'
    _assert_held(robot, home, ctrl)
    assert _move(robot, 'z', -100).ok
    clamped = _move(robot, 'z', -10)
    assert clamped.ok and clamped.code == 'LIMIT_CLAMPED'
    low, ctrl = robot.state(), robot.data.ctrl
    assert low.left.xyz_mm[2] == pytest.approx(11, abs=.05)
    assert _move(robot, 'z', -10).code == 'TABLE_COLLISION'
    assert _move(robot, 'x', 15, 'rotate').code == 'TABLE_COLLISION'
    _assert_held(robot, low, ctrl)
    robot.reset('bimanual_handover')
    assert _move(robot, 'y', -100).ok and _move(robot, 'y', -100).ok
    assert _move(robot, 'y', 30, arm='right').ok  # 170 mm is safe
    shared, ctrl = robot.state(), robot.data.ctrl
    contact = _move(robot, 'y', 30, arm='right')
    assert contact.code == 'SELF_COLLISION' and 'gripper_base' in contact.message
    close = _move(robot, 'y', 100, arm='right')
    assert close.code == 'SELF_COLLISION' and 'gripper_base' in close.message
    _assert_held(robot, shared, ctrl)


def test_offset_approach_and_true_link_contact(robot):
    robot.reset('bimanual_handover')
    assert _move(robot, 'x', -100).ok
    for _ in range(3):
        assert _move(robot, 'y', -100).ok
    state, ctrl = robot.state(), robot.data.ctrl
    gap = np.linalg.norm(np.subtract(state.left.xyz_mm, state.right.xyz_mm))
    assert gap == pytest.approx(141.42, abs=.15)  # blocked by the old 165 mm rule
    collision = _move(robot, 'y', -100)
    assert collision.code == 'SELF_COLLISION' and 'link' in collision.message
    _assert_held(robot, state, ctrl)


@pytest.mark.parametrize('translate', [True, False])
def test_legal_stop_is_not_a_rejection(robot, monkeypatch, translate):
    # Reproduce the reported residual at the *exact* stop. Even when no QP
    # improves it, the candidate must survive the final FK acceptance check.
    d = copy(robot.data)
    d.joint('left_joint4').qpos[0] = robot.model.joint('left_joint4').range[1]
    mj.mj_forward(robot.model, d)
    xyz, rot = pose(d, 'left')
    target = xyz + [.00042, 0, 0]
    orientation = Rotation.from_euler('x', 1.31, degrees=True) * rot
    monkeypatch.setattr(mink, 'solve_ik', lambda *a, **kw: np.zeros(robot.model.nv))
    result = robot._ik['left'].solve(d, target, orientation, translate=translate)
    assert result.ok and result.limit_joints == ('left_joint4',)
    assert result.pos_err_mm == pytest.approx(.42)
    assert result.rot_err_deg == pytest.approx(1.31)
    assert within_tolerance(3, 8 if translate else 2, translate)
    assert not within_tolerance(3.001, 0, translate)


@pytest.mark.parametrize('arm', ARMS)
def test_mink_retract_and_50_clicks(robot, arm, monkeypatch):
    robot.reset('bimanual_handover')
    for delta in (100, 80, 40):
        assert _move(robot, 'z', delta, arm=arm).ok
    joint = arm+'_joint4'
    assert robot.data.actuator(joint).ctrl[0] == pytest.approx(robot.model.joint(joint).range[1], abs=1e-6)
    assert robot.data.joint(joint).qpos[0] == pytest.approx(robot.model.joint(joint).range[1], abs=.0001)
    at_stop, ctrl = robot.state(), robot.data.ctrl
    failed = _move(robot, 'z', 80, arm=arm)
    assert not failed.ok and failed.code == 'JOINT_LIMIT' and joint in failed.limit_joints
    assert failed.pos_err_mm > 3
    _assert_held(robot, at_stop, ctrl)

    # Measure the sum of all real IK calls in one click, excluding dynamics.
    solver = robot._ik[arm]
    original = solver.solve
    knots, times = [], []

    def timed(*args, **kwargs):
        start = perf_counter()
        result = original(*args, **kwargs)
        knots.append((perf_counter()-start)*1000)
        assert np.all((solver.low <= result.q) & (result.q <= solver.high))
        return result

    monkeypatch.setattr(solver, 'solve', timed)
    z = getattr(at_stop, arm).xyz_mm[2]
    for i in range(50):
        delta = (-80, 80, -40, 40)[i % 4]
        knots.clear()
        result = _move(robot, 'z', delta, arm=arm)
        assert result.ok and result.code == 'OK', (i, result)
        assert len(knots) == abs(delta)//10
        times.append(sum(knots))
        z += delta
        assert getattr(robot.state(), arm).xyz_mm[2] == pytest.approx(z, abs=1)
    print(arm, '50 clicks, IK ms P50/P95/max', np.percentile(times, [50, 95, 100]))
    assert max(times) < 15


def test_translation_relaxes_only_when_needed(robot):
    for delta in (100, 80, 40):
        assert _move(robot, 'z', delta).ok
    high, ctrl = robot.state(), robot.data.ctrl
    assert high.left.xyz_mm == pytest.approx((0, 100, 340), abs=3)
    assert 1 < np.linalg.norm(high.left.rpy_deg) <= 8
    limited = _move(robot, 'z', 40)
    assert limited.code == 'JOINT_LIMIT' and 'left_joint4' in limited.limit_joints
    assert limited.pos_err_mm > 3 and 7.5 < limited.rot_err_deg <= 8
    _assert_held(robot, high, ctrl)


@pytest.mark.parametrize('arm', ARMS)
@pytest.mark.parametrize('physical', [False, True], ids=['corridor', 'task-zones'])
def test_reachability_grid(robot, arm, physical):
    """Full IK strip, plus a finer contact-checked grid in the three usable zones."""
    robot.reset('bimanual_handover')
    m, d = robot.model, copy(robot.data)
    other, side = ('right', -1) if arm == 'left' else ('left', 1)
    assert solve(m, d, other, [.1, side*.39, .08], Rotation.identity()).ok
    parked = pose(d, other)[0]
    joints = arm_slice(m, arm)
    seed = d.qpos[joints].copy()
    if physical:
        # 40 mm cube: allow ±20 mm centring error inside the box, not on its walls.
        xs = range(-40, 41, 10)
        ys = [*range(-220, -179, 10), *range(-40, 41, 10), *range(180, 221, 10)]
    else:
        xs, ys = range(-40, 41, 20), range(-240, 241, 20)
    jac = np.empty((6, m.nv))
    margins, errors = [], []
    for x, y, z in product(xs, ys, (40, 80, 120, 160, 200)):
        d.qpos[joints] = seed  # independent trials, no favourable scan order
        gap = .020 if y < -100 else .050
        d.joint(arm+'_gripper_joint1').qpos[0] = gap
        d.joint(arm+'_gripper_joint2').qpos[0] = -gap
        target = np.array([x, y, z])/1000
        result = robot._ik[arm].solve(d, target, Rotation.identity(), translate=True)
        actual, rot = pose(d, arm)
        assert result.ok, (target, result)
        errors.append((np.linalg.norm(actual-target)*1000, np.rad2deg(rot.magnitude())))
        assert unsafe(m, d, arm, actual, rot, parked) is None
        if physical:
            for a, b in d.contact.geom:
                assert {m.geom(a).name, m.geom(b).name} in (
                    {'orange', 'table'}, {'floor', 'table'}), (arm, target, a, b)
        mj.mj_jacSite(m, d, jac[:3], jac[3:], m.site(arm+'_tcp').id)
        sigma = np.linalg.svd(jac[:, joints], compute_uv=False)[-1]
        lower, upper = m.jnt_range[joints].T
        margin = np.minimum(result.q-lower, upper-result.q).min()
        margins.append((np.rad2deg(margin), sigma))
    print(arm, len(errors), 'grid points, max mm/deg', np.max(errors, 0),
          'min joint margin deg / sigma', np.min(margins, 0))
    assert len(errors) == (855 if physical else 625)
    assert np.all(np.max(errors, 0) < [.01, .01])
    # Preserve the original 10 degree gate through 160 mm. At the new high
    # plane, test the physical margin separately without narrowing the grid.
    by_height = np.array(margins).reshape(-1, 5, 2)
    assert np.all(by_height[:, :4] > [10, .07])
    assert np.all(by_height[:, 4] > [5, .07])


def test_interrupt_during_dynamics(robot, monkeypatch):
    stop = Event()
    step = mj.mj_step
    threads = set()
    start = robot.data.time

    def interrupt(model, data):
        threads.add(current_thread())
        step(model, data)
        if data.time - start >= .066:
            stop.set()

    monkeypatch.setattr(mj, 'mj_step', interrupt)
    req = StepRequest(arm='left', mode='translate', axis='z', delta=-80)
    assert robot.step(req, stop).code == 'ESTOP_ACTIVE'
    assert robot.gripper(GripperRequest(arm='left', action='close'), stop).code == 'ESTOP_ACTIVE'
    brake = robot.data
    sleep(.18)
    assert threads == {robot._thread}
    assert robot.data.time > brake.time + .1
    np.testing.assert_array_equal(robot.data.ctrl, brake.ctrl)
    # Brake in place, with no teleport to either endpoint.
    assert 45 < robot.state().left.xyz_mm[2] < 119


@pytest.mark.parametrize('arm', ARMS)
def test_symmetric_jaws(robot, arm):
    for mm in (0, 33, 100):
        assert robot.gripper(GripperRequest(arm=arm, action='set', opening_mm=mm), Event()).ok
        a, b = (robot.data.joint(arm+'_gripper_joint'+i).qpos[0] for i in '12')
        assert abs(a+b) < 1e-6
        assert getattr(robot.state(), arm).jaw_mm == pytest.approx(mm, abs=.01)


def _object_contacts(robot):
    cube = robot.model.geom('orange').id
    return {robot.model.geom(int(g)).name for c in robot.data.contact if cube in c.geom
            for g in c.geom if g != cube}


def test_realtime_freefall_rim_impact_and_rest(robot, monkeypatch):
    # Test initial condition only. Neither the fall nor the impact is driven by
    # commands. Observe each actual tick to capture even a single rim contact.
    m, step = robot.model, mj.mj_step
    cube = m.geom('orange').id
    walls = set(np.flatnonzero(m.geom_bodyid == m.body('bin').id)) - {m.geom('floor').id}
    samples = []
    rested = Event()

    def observe(model, d):
        step(model, d)
        if rested.is_set():
            return
        obj = d.joint('object')
        rim = any(cube in pair and not walls.isdisjoint(pair) for pair in d.contact.geom)
        samples.append((perf_counter()-start, d.time-t0, *obj.qpos[:3], *obj.qvel[:3],
                        np.linalg.norm(obj.qvel[3:]), np.linalg.norm(d.joint('bin_joint').qvel), rim))
        if d.time - t0 >= 1.2:
            rested.set()

    with robot._lock:
        d = robot._live
        obj = d.joint('object')
        obj.qpos[:3] = [.060, -.1, .25]
        obj.qpos[3:] = Rotation.from_euler('xyz', [8, -12, 5], degrees=True).as_quat(scalar_first=True)
        obj.qvel[:] = [.045, .015, 0, 0, 0, 0]
        mj.mj_forward(m, d)
        t0, start = d.time, perf_counter()
        monkeypatch.setattr(mj, 'mj_step', observe)
    assert rested.wait(2.5)
    wall, t, x, y, z, vx, vy, vz, spin, box_speed, rim = np.array(samples).T
    np.testing.assert_allclose(np.diff(t), .002, atol=1e-10)
    assert np.max(abs(t-wall)) < .08
    falling = t < .18
    assert falling.sum() >= 89 and np.all(np.diff(z[falling]) < 0)
    assert max(abs(np.diff(z))) < .005
    np.testing.assert_allclose(vz[falling], -9.81*t[falling], atol=1e-5)
    np.testing.assert_allclose(z[falling], .25-4.905*t[falling]**2, atol=.002)
    np.testing.assert_allclose(x[falling], .060+.045*t[falling], atol=1e-6)
    assert 0.18 < t[rim > 0][0] < .21 and max(spin[falling]) < .01
    assert max(spin[rim > 0]) > 1 and max(vz) > .05 and max(box_speed[rim > 0]) > .001
    assert max(spin[-50:]) < .01 and max(box_speed[-50:]) < .001
    assert np.max(np.abs([vx[-50:], vy[-50:], vz[-50:]])) < .001
    assert z[-1] == pytest.approx(.026, abs=.0001) and robot.state().task_success
    print('drop: sim/wall s', t[-1], wall[-1], 'rim s', t[rim > 0][0],
          'peak rad/s', max(spin), 'rest mm', z[-1]*1000)


def test_live_release_visible_during_and_after_request(robot):
    assert _move(robot, 'z', -100).ok
    assert robot.gripper(GripperRequest(arm='left', action='close'), Event()).ok
    for dz in (100, 100, 30):
        assert _move(robot, 'z', dz).ok
    assert _object_contacts(robot) == {'left_pad1', 'left_pad2'}
    assert robot.state().object_mm[2] == pytest.approx(250, abs=2)
    camera = 'table_side'
    initial = robot.render(camera)
    with ThreadPoolExecutor(max_workers=1) as pool:
        start = perf_counter()
        request = pool.submit(robot.gripper, GripperRequest(arm='left', action='open'), Event())
        sleep(.075)
        partial = robot.state()
        frame = robot.render(camera)
        assert not request.done() and 40 < partial.left.jaw_mm < 100
        assert request.result(timeout=2).ok
        elapsed = perf_counter() - start
    # The actuator has arrived but the released cube still has farther to fall.
    z = robot.state().object_mm[2]
    falling = robot.render(camera)
    sleep(.055)
    assert 20 < robot.state().object_mm[2] < z < partial.object_mm[2] < 250
    sleep(.45)
    assert robot.state().object_mm[2] == pytest.approx(20, abs=.1)
    assert _object_contacts(robot) == {'table'}
    assert len({initial, frame, falling, robot.render(camera)}) == 4
    print('open s', elapsed, 'cube mm while opening / at return', partial.object_mm[2], z)


def test_airborne_handover(robot):
    assert robot.reset('bimanual_handover').ok
    left = {'left_pad1', 'left_pad2'}
    right = {'right_pad1', 'right_pad2'}

    def move(arm, axis, delta, mode='translate'):
        result = _move(robot, axis, delta, mode, arm)
        assert result.ok, (arm, axis, delta, result)

    def grip(arm, action):
        result = robot.gripper(GripperRequest(arm=arm, action=action), Event())
        assert result.ok, result

    # Both jaws pinch along X, on opposite edges of the free 40 mm cube.
    # Grasp the upper +Y edge first, leaving space on -Y for the tilted wrist.
    for _ in range(6):
        move('left', 'z', 15, 'rotate')
    move('left', 'y', 20)
    move('left', 'z', -80)
    grip('left', 'close')
    move('left', 'z', 100)
    assert _object_contacts(robot) == left
    for _ in range(2):
        move('left', 'y', -100)
    assert robot.state().object_mm == pytest.approx((0, 0, 120), abs=1)
    assert _object_contacts(robot) == left

    for _ in range(6):
        move('right', 'z', 15, 'rotate')
    move('right', 'y', 80)
    for _ in range(4):
        move('right', 'x', 15, 'rotate')
    move('right', 'y', 96)
    assert robot.state().right.jaw_mm > 99 and _object_contacts(robot) == left
    grip('right', 'close')
    state = robot.state()
    gap = np.linalg.norm(np.subtract(state.left.xyz_mm, state.right.xyz_mm))
    assert 45 <= gap <= 60
    assert _object_contacts(robot) == left | right
    assert state.object_mm == pytest.approx((0, 0, 120), abs=1)
    print('airborne shared grip TCP gap mm', round(gap, 3), 'cube mm', np.round(state.object_mm, 3))

    # Prove independent load transfer, not just transient four-pad contact.
    grip('left', 'open')
    move('left', 'y', 100)
    move('right', 'z', 40)
    move('right', 'y', -80)
    assert _object_contacts(robot) == right
    assert robot.state().object_mm == pytest.approx((0, -80, 160), abs=2)


@pytest.mark.parametrize('scene', LAYOUTS)
@pytest.mark.parametrize('presets', [False, True])
def test_contact_pick_place(robot, scene, presets):
    assert robot.reset(scene).ok
    lifted, elapsed = set(), []
    for url, payload in actions(scene, presets=presets):
        arm = payload['arm']
        if arm == 'right':
            # No reaching through the other gripper: left has released and retreated.
            assert robot.state().left.xyz_mm == pytest.approx((0, 200, 120), abs=3)
        t0 = perf_counter()
        if url == '/api/step':
            if presets:
                assert abs(payload['delta']) in (10, 40, 80)
            result = robot.step(StepRequest(**payload), Event())
        else:
            result = robot.gripper(GripperRequest(**payload), Event())
        elapsed.append((perf_counter()-t0)*1000)
        assert result.ok, (payload, result)
        assert not robot.data.warning.number.any()
        state = robot.state()
        contacts = _object_contacts(robot)
        if payload.get('action') == 'close':
            assert getattr(state, arm).jaw_mm == pytest.approx(40, abs=.5)
            assert {arm+'_pad1', arm+'_pad2'} <= contacts
        if state.object_mm[2] > 90:
            assert contacts == {arm+'_pad1', arm+'_pad2'}
            lifted.add(arm)
        if scene == 'bimanual_handover' and arm == 'left' and payload.get('action') == 'open':
            assert contacts == {'table'} and state.object_mm == pytest.approx((0, 0, 20), abs=3)
            print('relay mm', np.round(state.object_mm, 3))
    assert lifted == ({'left'} if scene == 'single_pick_place' else set(ARMS))
    assert state.task_success and state.in_box and contacts == {'floor'}
    assert state.object_mm == pytest.approx((0, LAYOUTS[scene][1]*1000, 26), abs=5)
    assert state.left.jaw_mm > 99 and state.right.jaw_mm > 99
    print(scene, len(elapsed), 'actions, max ms', max(elapsed), 'final mm', np.round(state.object_mm, 3))


def test_cameras(robot):
    assert robot.model.vis.quality.offsamples == 0
    samples = []
    for i in range(31):
        # Switch scenes outside timing; measure GL + JPEG on fresh snapshots.
        robot.reset('single_pick_place' if i % 2 == 0 else 'bimanual_handover')
        row = []
        for cam in CAMERAS:
            t0 = perf_counter()
            jpeg = robot.render(cam)
            row.append((perf_counter()-t0)*1000)
            if not i:
                image = Image.open(BytesIO(jpeg))
                assert image.format == 'JPEG' and image.size == (640, 480)
                rgb = np.asarray(image)
                assert rgb.mean() > 20 and rgb.std() > 15
                if cam != 'right_wrist':
                    r, g, b = rgb.transpose(2, 0, 1)
                    assert ((r > 165) & (g < 135) & (b < 65)).sum() > 50
        samples.append(row)

    def wrist_pixels():
        return np.array(Image.open(BytesIO(robot.render('left_wrist'))), dtype=float)

    # Even at rest the live physics loop can move a shadow by a fraction of a pixel.
    still = wrist_pixels()
    assert abs(wrist_pixels() - still).mean() < 1
    assert _move(robot, 'z', -80).ok
    assert abs(wrist_pixels() - still).mean() > 3
    warm = np.array(samples[1:])
    print('first ms', sum(samples[0]), 'camera means ms', warm.mean(axis=0),
          '30 rounds p50/p95/max ms', np.percentile(warm.sum(axis=1), [50, 95, 100]))


def test_gso_provenance_and_assets():
    manifest = json.loads((GSO/'PROVENANCE.json').read_text())
    assert manifest['commit'] == '6ff8d275cebfd5b47e49685e3cfbe64b20e49a3c'
    assert 5 <= len(manifest['objects']) <= 6
    for key, info in manifest['objects'].items():
        for name, digest in info['sha256'].items():
            assert hashlib.sha256((GSO/key/name).read_bytes()).hexdigest() == digest
        m = mj.MjModel.from_xml_path(str(GSO/key/'model.xml'))
        assert m.nmesh == m.ngeom == 33 and m.ntex == 1
        assert m.joint(key+'_free').type[0] == mj.mjtJoint.mjJNT_FREE
        assert .08 <= m.body(key).mass[0] <= .25
        visual = m.geom(key+'_model')
        assert visual.matid[0] == m.material(key).id and not (visual.contype[0] or visual.conaffinity[0])
        assert np.all(m.geom_group[1:] == 3) and np.all(m.geom_rgba[1:, 3] == 0)
        assert np.all(m.geom_condim[1:] == 4) and np.all(m.geom_contype[1:] == 1)
        assert np.allclose(m.geom_friction[1:], [1, .01, .002])
        d = mj.MjData(m)
        mj.mj_forward(m, d)
        # Compiled mesh coordinates are in MuJoCo's principal-axis frames.
        points = []
        for g, mesh in enumerate(m.geom_dataid):
            start = m.mesh_vertadr[mesh]
            vertices = m.mesh_vert[start:start+m.mesh_vertnum[mesh]]
            points.append(vertices @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
        world = np.concatenate(points)
        assert world[:, 2].min() == pytest.approx(.002, abs=1e-6)
        assert .035 <= np.ptp(world[:, 1]) <= .075


def _check_gso_texture(robot, camera, ids):
    # Change only the draw-list material, not the live model or physics state.
    jpeg = robot.render(camera)
    with Image.open(BytesIO(jpeg)) as image:
        assert image.format == 'JPEG' and image.size == (640, 480)
        pixels = np.asarray(image)
        assert pixels.mean() > 20 and pixels.std() > 15
    gl = robot._renderer.gl
    original = robot._renderer.rgb.astype(int)
    for key in ids:
        mat = robot.model.material(key).id
        geom, = [g for g in gl.scene.geoms[:gl.scene.ngeom] if g.matid == mat]
        geom.matid = -1
        plain = gl.render()
        geom.matid = mat
        changed = np.count_nonzero(np.max(abs(original - plain), axis=2) > 25)
        assert changed > 100, (camera, key, changed)


@pytest.mark.parametrize('scene', GSO_LAYOUTS)
def test_gso_realtime_and_cameras(robot, scene):
    assert robot.reset(scene).ok
    keys = list(GSO_LAYOUTS[scene])
    m = robot.model
    initial = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, initial, m.key(scene).id)
    mj.mj_forward(m, initial)
    assert m.nmesh == 11 + 33*len(keys) and m.neq == 2
    for key in keys:
        assert not np.any(m.geom_bodyid[initial.contact.geom] == m.body(key).id)
    sleep(1)
    d = robot.data
    assert d.time >= .95 and not d.warning.number.any()
    assert np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()
    for key in keys:
        assert np.linalg.norm(d.joint(key+'_free').qvel) < 1e-5
        assert d.body(key).xpos == pytest.approx(initial.body(key).xpos, abs=.004)
        assert any({m.body(key).id, 0} == set(m.geom_bodyid[pair]) for pair in d.contact.geom)
    _check_gso_texture(robot, 'head_overview', keys)
    _check_gso_texture(robot, 'table_side', keys)
    _check_gso_texture(robot, 'left_wrist', keys[:1])
    # The right wrist initially faces the empty bin in the relay task.
    _check_gso_texture(robot, 'right_wrist', keys[2:])
    start_sim, start = robot.data.time, perf_counter()
    for _ in range(20):
        for camera in CAMERAS:
            robot.render(camera)
    wall = perf_counter() - start
    elapsed = robot.data.time - start_sim
    print(scene, '4x640x480 Hz', round(20/wall, 2), 'real-time factor', round(elapsed/wall, 3))
    assert 20/wall >= 10 and .95 < elapsed/wall < 1.05


def test_gso_contact_handover(robot):
    scene = 'gso_bimanual_handover'
    assert robot.reset(scene).ok
    lifted = set()
    for url, payload in actions(scene):
        arm = payload['arm']
        if arm == 'right' and payload.get('axis') == 'z' and payload['delta'] == -80 and 'right' not in lifted:
            _check_gso_texture(robot, 'right_wrist', ['chocolates'])
        if url == '/api/step':
            result = robot.step(StepRequest(**payload), Event())
        else:
            result = robot.gripper(GripperRequest(**payload), Event())
        assert result.ok, (payload, result)
        state = robot.state()
        if state.object_mm[2] > 90:
            assert robot._grasp_contact(robot.data, arm)
            lifted.add(arm)
        if arm == 'left' and payload.get('action') == 'open':
            assert state.object_mm == pytest.approx((0, 0, 23), abs=4)
    assert lifted == set(ARMS) and state.task_success and state.objects[0].released_in_box
    assert state.object_mm == pytest.approx((0, -200, 29), abs=10)
