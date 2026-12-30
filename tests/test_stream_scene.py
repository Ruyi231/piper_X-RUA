"""The optimized live draw list is not a change to the camera or sensors."""
import mujoco as mj
import numpy as np
import pytest

from shared.schemas import CAMERAS
from sim import perception
from sim.stream_scene import StreamScene
from tests.rua_trials import OfflineRobot


@pytest.fixture(scope='module')
def robot():
    driver = OfflineRobot()
    yield driver
    driver.close()


def test_prepare_graphics_does_not_expose_freeze_or_move(robot):
    live, frame = robot._live, robot._frame
    before = live.time, live.qpos.copy(), live.ctrl.copy()
    robot.prepare_renderer()
    original = robot._renderer
    assert original is not None and original._stream is None
    robot.prepare_renderer()
    assert robot._renderer is original and robot._frame is frame and robot._live is live
    assert live.time == before[0]
    np.testing.assert_array_equal(live.qpos, before[1])
    np.testing.assert_array_equal(live.ctrl, before[2])


def test_preview_budget_uses_full_turn_cost_and_recovers():
    from sim.camera_renderer import PreviewBudget
    budget = PreviewBudget()
    now = 0.

    def render(elapsed, cameras=CAMERAS):
        nonlocal now
        for name in cameras:
            budget.start(now)
            budget.record(name, now, now + elapsed)
            now += elapsed

    # One slow observation, parallel JPEG writes or a lone subscriber must
    # not switch off the side shadow. Only complete sets of live draws count.
    render(.03)
    render(.011)
    now += .2
    render(.011)
    assert not budget.light_side
    render(.02)
    assert not budget.light_side
    render(.02)
    assert budget.light_side
    for _ in range(89):
        render(.011)
        now += .02
    assert budget.light_side
    render(.011)
    assert not budget.light_side

    render(.025)
    render(.025)
    assert budget.light_side
    for _ in range(40):
        render(.05, ['table_side'])
    assert not budget.light_side
    render(.025)
    render(.025)
    assert budget.light_side
    assert not budget.start(now + 1.)


def test_overloaded_preview_preserves_sensor_exposures_and_head_shadows(robot, monkeypatch):
    from sim.camera_renderer import PreviewBudget
    monkeypatch.delenv('PIPERX_STREAM_SHADOWS', raising=False)
    robot.reset('pantry_shelf')
    current = robot.data
    renderer = robot._graphics(current)
    gl = renderer.gl
    snapshot = current.time, current.qpos, current.mocap_pos, current.mocap_quat
    depth, params = perception.capture(gl, current, 'table_side', depth=True)
    color, _ = perception.capture(gl, current, 'table_side')
    regular = np.asarray(renderer.image(current, 'table_side'))
    assert isinstance(renderer._budget, PreviewBudget)
    monkeypatch.setattr(renderer._budget, 'start', lambda now: True)
    for camera in CAMERAS:
        expected = np.asarray(renderer.image(current, camera, stream=True))
        if camera == 'table_side':
            # Only this preview gives up a shadow pass. Still rendered anew.
            expected = np.asarray(renderer._read(False))
            assert np.any(expected != regular)
        preview = renderer.stream(snapshot, camera, adaptive=True)
        np.testing.assert_array_equal(np.asarray(preview), expected)
        assert gl.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]
    np.testing.assert_array_equal(robot.stream_image('table_side'), regular)
    np.testing.assert_array_equal(perception.capture(gl, current, 'table_side')[0], color)
    fresh, recalibrated = perception.capture(gl, current, 'table_side', depth=True)
    np.testing.assert_array_equal(fresh, depth)
    assert recalibrated == params

def test_preview_can_keep_both_shadows(robot, monkeypatch):
    monkeypatch.setenv('PIPERX_STREAM_SHADOWS', 'full')
    robot.reset('pantry_drawer')
    renderer = robot._graphics(robot.data)
    assert renderer._budget is None
    # Opting out keeps both live views identical to the quiet profile.
    for camera in ('head_overview', 'table_side'):
        _, preview = robot.timed_stream_image(camera)
        np.testing.assert_array_equal(np.asarray(preview), np.asarray(robot.stream_image(camera)))


def _visibility_probe(monkeypatch, *, moving_light=False):
    # The object starts outside the fixed camera and can move into the image.
    source = mj.MjModel.from_xml_string("""
        <mujoco><worldbody>
          <camera name="fixed" pos="0 0 1"/>
          <camera name="other" pos="3 0 1"/>
          <camera name="tracking" mode="targetbody" target="mobile" pos="0 0 1"/>
          <light type="directional" pos="0 0 2" castshadow="true"/>
          <geom name="wall" type="box" size=".1 .1 .1" pos="3 0 0"/>
          <body name="mobile" pos="3 0 0">
            <freejoint/>
            <geom name="piece" type="sphere" size=".03"/>
            <camera name="mounted" pos="0 0 1"/>
          </body>
        </worldbody></mujoco>""")
    if moving_light:
        source.light_bodyid[0] = source.body('mobile').id
    scene = mj.MjvScene(source, maxgeom=32)
    draw = StreamScene(source)
    data = mj.MjData(source)
    calls = []
    original = draw._outside

    def count(eyes, shadows):
        calls.append(shadows)
        return original(eyes, shadows)

    def update(camera, x, shadows=True):
        data.qpos[0] = x
        draw.update(scene, camera, (data.time, data.qpos, data.mocap_pos, data.mocap_quat), shadows=shadows)
        return {source.geom(g.objid).name: g.pos.copy() for g in scene.geoms[:scene.ngeom]
                if g.objtype == mj.mjtObj.mjOBJ_GEOM}

    monkeypatch.setattr(draw, '_outside', count)
    return update, calls


def test_only_world_decor_visibility_is_reused(monkeypatch):
    update, calls = _visibility_probe(monkeypatch)
    assert 'wall' not in update('fixed', 3)
    assert 'wall' in update('other', 3)
    for x in (0., -.1, .2):
        visible = update('fixed', x)
        assert 'wall' not in visible
        np.testing.assert_allclose(visible['piece'], [x, 0, 0])
    assert calls == [True, True]
    # Changing the shadow policy invalidates the draw list but not other views.
    update('fixed', 0, False)
    update('fixed', 0, False)
    update('other', 0)
    assert calls == [True, True, False]
    for x in (3., 0.):
        assert ('wall' in update('mounted', x, False)) == (x == 3.)
        update('tracking', x)
    assert calls[3:] == [False, True, False, True]


def test_moving_shadow_light_disables_static_shadow_culling_cache(monkeypatch):
    update, calls = _visibility_probe(monkeypatch, moving_light=True)
    for shadows in (True, False):
        update('fixed', 3, shadows)
        update('fixed', 0, shadows)
    assert calls == [True, True, False]


@pytest.mark.parametrize('scene', ['single_pick_place', 'gso_semantic_sorting', 'kitchen_breakfast',
                                   'kitchen_canister', 'pantry_drawer', 'pantry_shelf',
                                   'workshop_bridge', 'workshop_keying'])
def test_offscreen_culling_matches_full_draw_and_preserves_depth(robot, scene):
    robot.reset(scene)
    m = robot.model
    mj.mj_step(m, robot._live, nstep=250)
    original = m.geom_group.copy()
    renderer = robot._graphics(robot.data)
    gl = renderer.gl
    buffer = None
    for offset in (0., .45, -.42):
        # Test only: articulate the camera mounts on a stopped copy. No
        # unverified positions are sent to a running simulation or service.
        for arm, sign in (('left', 1), ('right', -1)):
            for name, scale in (('joint1', .5), ('joint5', .8), ('joint6', 1.)):
                i = m.joint(arm+'_'+name).id
                addr = m.jnt_qposadr[i]
                robot._live.qpos[addr] = np.clip(m.key(scene).qpos[addr]+offset*sign*scale, *m.jnt_range[i])
        snapshot = robot.data
        qpos = snapshot.qpos.copy()
        if not offset:
            before = perception.capture(gl, snapshot, 'head_overview', depth=True)[0]
        for camera in CAMERAS:
            full = np.asarray(renderer.image(snapshot, camera, stream=True))
            count = gl.scene.ngeom
            streamed = np.asarray(robot.stream_image(camera))
            if buffer is None:
                buffer = renderer._stream.data
                assert not np.shares_memory(buffer.model.geom_group, m.geom_group)
            assert renderer._stream.data is buffer
            assert gl.scene.ngeom <= count
            if camera.endswith('_wrist') and not offset:
                assert gl.scene.ngeom < count
            assert streamed.shape == (480, 640, 3)
            np.testing.assert_array_equal(streamed, full, err_msg=f'{scene} {camera} {offset}')
            np.testing.assert_array_equal(robot._live.qpos, qpos)
            np.testing.assert_array_equal(m.geom_group, original)
        assert gl.scene.flags[mj.mjtRndFlag.mjRND_SHADOW]
        if not offset:
            after = perception.capture(gl, robot.data, 'head_overview', depth=True)[0]
            np.testing.assert_array_equal(after, before)
