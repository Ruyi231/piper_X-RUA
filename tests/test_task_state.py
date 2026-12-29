"""The same Web/episode contract for tasks with and without a storage box."""
from typing import get_args

import numpy as np

from shared.scenes import SCENES
from shared.objects import WORK_ITEMS
from shared.schemas import CAMERAS, Scene
from sim.task_stations import STATIONS
from tests.rua_trials import OfflineRobot


def test_catalog_reset_round_trip():
    assert set(get_args(Scene)) == set(SCENES)
    assert {k for k, v in SCENES.items() if v['kind'] != 'place'} == set(STATIONS) | set(WORK_ITEMS)
    assert set(STATIONS).isdisjoint(WORK_ITEMS)
    robot = OfflineRobot()
    try:
        for scene in (*STATIONS, 'gso_relayout', 'single_pick_place', *STATIONS):
            assert robot.reset(scene).ok
            assert len(robot._models) <= 4 and robot._arm_views.keys() == robot._models.keys()
            for _ in range(125):
                robot._tick()
            state = robot.state()
            assert state.scene == scene and not state.task_success and state.task_progress == 0.
            assert robot._contact_error(robot.data) is None
            if scene in STATIONS:
                assert state.object_mm is None and not state.in_box
                assert [o.id for o in state.objects] == list(STATIONS[scene])
                m = robot.model
                for name in STATIONS[scene]:
                    for part in ('pad1', 'shank1', 'gripper_base'):
                        pair = m.geom('left_'+part).id, m.geom(name).id
                        assert robot._allowed[pair] == (part == 'pad1')
                        assert not robot.program_contacts('left', False)[pair]
                frames, _ = robot.capture_observation()
                assert set(frames) == set(CAMERAS)
                for rgb, _ in frames.values():
                    assert rgb.shape == (480, 640, 3) and np.std(rgb) > 10
            elif scene == 'gso_relayout':
                assert robot.data.body('bin').xpos[1] > .15
                assert all(o.xyz_mm[1] < 0 for o in state.objects)
    finally:
        robot.close()


def relayout_pixels(image):
    from scipy import ndimage
    from tests.test_skills import centroid

    red, g, b = image.astype(int).transpose(2, 0, 1)
    labels, _ = ndimage.label((g-red > 25) & (b-red > 20) & (abs(g-b) < 55))
    mask = labels == np.bincount(labels.ravel())[1:].argmax()+1
    y, x = np.unravel_index(ndimage.distance_transform_edt(mask).argmax(), mask.shape)
    dest = centroid((red > 175) & (red < 222) & (red-g > 41) & (g-b > 39) & (b > 70))
    return dict(target_uv=(int(x), int(y)), destination_uv=dest)


def test_relayout_pixel_pick_to_opposite_side():
    """The fixture picks two pixels. The planner does not receive the scene or asset IDs."""
    from threading import Event
    from shared.schemas import TidyRequest
    from sim import skill_executor
    from sim.placement_check import verify

    robot = OfflineRobot()
    try:
        robot.reset('gso_relayout')
        for _ in range(350):
            robot._tick()
        images, frame = robot.capture_observation(('head_overview',))
        req = TidyRequest(frame_id=frame['frame_id'], **relayout_pixels(images['head_overview'][0]))
        views = robot.skill_views(req.frame_id)
        result = skill_executor.run(robot, req, Event(), views, refresh=lambda: robot.skill_views(req.frame_id))
        assert result.ok and result.steps[-1]['stage'] == 'return_home', result
        assert verify(views, robot.skill_views(None), result.grasp['target_uv'],
                      result.grasp['destination_uv'])['confirmed']
        assert [o.id for o in robot.state().objects if o.released_in_box] == ['teal_bowl']
    finally:
        robot.close()
