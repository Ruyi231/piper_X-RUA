"""The same Web/episode contract for tasks with and without a storage box."""
from typing import get_args

import numpy as np

from shared.scenes import SCENES
from shared.schemas import CAMERAS, Scene
from sim.task_stations import STATIONS
from tests.rua_trials import OfflineRobot


def test_catalog_reset_round_trip():
    assert set(get_args(Scene)) == set(SCENES)
    assert {k for k, v in SCENES.items() if v['kind'] != 'place'} == set(STATIONS)
    robot = OfflineRobot()
    try:
        for scene in (*STATIONS, 'gso_relayout', 'single_pick_place', *STATIONS):
            assert robot.reset(scene).ok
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
