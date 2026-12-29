"""Guard the policy boundary as new environments and recordings are added."""
import ast
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from shared.objects import GSO_LAYOUTS, WORK_ITEMS
from shared.scenes import SCENES
from sim import grasp_planner, local_grasps
from sim.grasp_suggestions import suggest
from sim.region_profile import summarize
from tests.test_local_grasps import _box, _segment, _wall

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT/'skills'/'piperx-rua'
GENERIC = ('active_perception', 'contact_motion', 'control_trace', 'depth_evidence', 'frame_guard', 'grasp_suggestions', 'ik_solver',
           'facet_evidence', 'kinematics', 'local_fusion', 'motion_program', 'payload', 'perception', 'program_comparison',
           'region_profile', 'safety', 'surface_grasps', 'task_finish', 'trajectory_planner')


def test_clean_controller_start_does_not_load_legacy_policies(tmp_path):
    # Use a new interpreter: other tests deliberately import compatibility modules.
    program = """
import asyncio, sys
from pathlib import Path
from types import SimpleNamespace
from backend.app import Controller
from sim.mujoco_backend import MuJoCoBimanualBackend
from sim import active_perception, grasp_suggestions, control_trace
async def verify():
    driver = SimpleNamespace(skill_views=MuJoCoBimanualBackend.skill_views, close=lambda:None)
    controller = Controller(driver, Path(sys.argv[1]))
    assert controller.run_program.__module__ == 'sim.motion_program'
    await controller.streams.close()
asyncio.run(verify())
for module in ('legacy_targets', 'grasp_planner', 'local_grasps', 'placement_planner', 'skill_executor'):
    assert 'sim.' + module not in sys.modules, module
# Even an explicit old HTTP action must not cold-load the entire signal stack
# on a live server, where the import competes with four render feeds.
before = set(sys.modules)
from sim import skill_executor
assert 'scipy.signal' not in sys.modules.keys() - before
"""
    subprocess.run([sys.executable, '-B', '-X', 'utf8', '-c', program, str(tmp_path)], cwd=ROOT,
                   check=True, timeout=40)


def test_no_task_catalogue_or_test_routes_in_perception_planning_or_skill():
    labels = set(SCENES)
    for layout in (*GSO_LAYOUTS.values(), *WORK_ITEMS.values()):
        labels.update(layout)
        labels.update(value[0] for value in layout.values())
    denied = {'shared.objects', 'shared.scenes', 'scene_builder', 'furnishings', 'objectives',
              'task_state', 'task_stations', 'skill_executor', 'legacy_targets', 'grasp_planner',
              'local_grasps', 'manual_sequences', 'worksite_trials', 'retreat_planner', 'handover'}
    forbidden_symbols = {'WORK_ITEMS', 'GSO_LAYOUTS', 'STATIONS', 'GOALS', 'SCENES',
                         'task_success', 'task_progress', 'task_checks', 'object_mm', 'repair_retreat', 'with_standby'}
    sources = [ROOT/'sim'/(module+'.py') for module in GENERIC]
    sources.extend(SKILL.glob('*.py'))
    sources.extend((ROOT/'backend').glob('record*.py'))
    sources.extend((ROOT/'backend').glob('replay*.py'))
    for file in sources:
        for node in ast.walk(ast.parse(file.read_text(encoding='utf8'))):
            where = f'{file.name}:{getattr(node, "lineno", 0)}'
            if isinstance(node, ast.Constant) and isinstance(node.value, str):
                assert node.value not in labels, where
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                prefix = getattr(node, 'module', '') or ''
                paths = [prefix] + [f'{prefix}.{n.name}'.strip('.') for n in node.names]
                for name in paths:
                    assert name.removeprefix('sim.') not in denied, (where, name)
                    assert name.split('.')[0] != 'tests', where
            if isinstance(node, ast.Attribute):
                assert node.attr not in forbidden_symbols, where
            if isinstance(node, ast.Name):
                assert node.id not in forbidden_symbols, where
    for doc in SKILL.rglob('*.md'):
        text = doc.read_text(encoding='utf8')
        assert not any(name in text for name in labels), doc


def test_no_test_fixtures_in_runtime():
    for removed in (ROOT/'sim'/'sequences.py', ROOT/'sim'/'retreat_planner.py', SKILL/'handover.py'):
        assert not removed.exists()
    for folder in ('sim', 'shared', 'backend'):
        for file in (ROOT/folder).glob('*.py'):
            for node in ast.walk(ast.parse(file.read_text(encoding='utf8'))):
                if isinstance(node, ast.ImportFrom):
                    assert (node.module or '').split('.')[0] != 'tests', file
                elif isinstance(node, ast.Import):
                    assert not any(n.name.split('.')[0] == 'tests' for n in node.names), file


def test_driver_does_not_derive_permissions_from_task_catalogues():
    source = ast.parse((ROOT/'sim/mujoco_backend.py').read_text(encoding='utf8'))
    for node in ast.walk(source):
        if isinstance(node, ast.ImportFrom):
            assert node.module not in {'shared.objects', 'shared.scenes', 'task_stations', 'objectives'}
        if isinstance(node, ast.Name):
            assert node.id not in {'GSO_LAYOUTS', 'WORK_ITEMS', 'STATIONS', 'SCENES'}


def test_surface_hypotheses_ignore_legacy_classifiers_even_on_an_annulus(monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail('Agent region requested a class/part-specific planner')
    monkeypatch.setattr(grasp_planner, 'ring_profile', forbidden)
    monkeypatch.setattr(grasp_planner, 'candidates', forbidden)
    monkeypatch.setattr(local_grasps, 'propose', forbidden)
    for points in (_wall(24, 4, 46), _box(17, 22, 4, 49)):
        references = []
        for shift in (np.zeros(3), np.array([-77., 146., 9.])):
            sample = _segment(points+shift, support=shift[2], rim=shift[2])
            rows = suggest(sample, summarize(sample, sample.points[0]))
            assert rows and all(set(row) == {'xyz_mm', 'rpy_deg', 'opening_mm', 'expected_width_mm'} for row in rows)
            references.append([np.array(row['xyz_mm'])-shift for row in rows])
        np.testing.assert_allclose(*references, atol=1e-5)
