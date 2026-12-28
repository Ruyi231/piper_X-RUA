"""Seeded physical stress test: python -m tests.rua_trials --trials 200.

Run privately without sleeping: only the test clock changes. PD controls,
MuJoCo contacts, GL cameras, skills and the independent post-check are real.
Initial poses belong to the fixture; the policy sees pixels, never poses.
"""
import argparse
from collections import Counter
import json
from threading import Event
from time import perf_counter
from xml.etree import ElementTree as ET

import mujoco as mj
import numpy as np

from shared.schemas import TidyRequest
from sim.mujoco_backend import MuJoCoBimanualBackend
from sim.placement_check import verify
from sim.scene_builder import MODEL, OUT
from sim.skill_executor import run
from tests.test_skills import centroid


class OfflineRobot(MuJoCoBimanualBackend):
    def _run(self):
        self._stop.wait()

    def _submit(self, motion, duration, expected=None):
        assert self._motion is None and (expected is None or expected is self._live)
        self._motion = motion
        for _ in range(len(motion.controls)+501):
            self._tick()
            if motion.done.is_set():
                return motion.result
        raise TimeoutError('PD controller did not complete')


def fixture(rng, appearance, complex_scene, cylinder):
    root = ET.parse(MODEL).getroot()
    for node in root.findall('asset/*[@file]'):
        node.set('file', (OUT/node.get('file')).as_posix())
    # Shift hue, saturation and illumination independent of the layout RNG.
    material = root.find("asset/material[@name='orange']")
    material.set('rgba', f'1 {appearance.uniform(.04,.30)} {appearance.uniform(.01,.52)} 1')
    for light in root.findall('worldbody/light[@diffuse]'):
        scale = appearance.uniform(.95, 1.05)
        light.set('diffuse', ' '.join(str(float(k)*scale) for k in light.get('diffuse').split()))
    half = rng.uniform(.018, .027, size=3)
    geom = root.find(".//geom[@name='orange']")
    if cylinder:
        geom.set('type', 'cylinder')
        half = half[[0, 2]]
    geom.set('size', ' '.join(map(str, half)))
    # Second free body and independent contacts in cluttered trials.
    if complex_scene:
        body = ET.SubElement(root.find('worldbody'), 'body', name='neighbour')
        ET.SubElement(body, 'freejoint', name='distractor')
        ET.SubElement(body, 'geom', type='box', size='.017 .017 .022', mass='.05', rgba='.12 .22 .7 1')
        for frame in root.findall('keyframe/key'):
            frame.set('qpos', frame.get('qpos')+' .05 -.1 .03 1 0 0 0')
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding='unicode')), half[-1]


def trial(robot, rng, height, complex_scene):
    robot.reset('single_pick_place')
    d = robot._live
    angle = rng.uniform(-np.pi, np.pi)/2
    d.joint('object').qpos[:] = [rng.uniform(-.045, .045), rng.uniform(.075, .155), height+.002,
                                  np.cos(angle), 0, 0, np.sin(angle)]
    box = d.joint('bin_joint').qpos
    box[:2] = [rng.uniform(-.02, .02), rng.uniform(-.145, -.088)]
    if complex_scene:
        # Register support contacts for the added body only; keep the arms
        # and grasp-contact oracle unchanged.
        other = d.model.geom_bodyid == d.body('neighbour').id
        bin_parts = d.model.geom_bodyid == d.body('bin').id
        robot._allowed[np.ix_(other, bin_parts)] = True
        robot._allowed[np.ix_(bin_parts, other)] = True
        d.joint('distractor').qpos[:2] = box[:2]+[rng.uniform(.040, .054), rng.uniform(-.033, .033)]
    mj.mj_step(d.model, d, nstep=250)
    images, meta = robot.capture_observation(('head_overview',))
    # Stand-in for a VLM. No fixture geometry goes into the request.
    r, g, b = images['head_overview'][0].astype(int).transpose(2, 0, 1)
    mask = (r > 180) & (r-g > 104) & (b < 180)
    floor = (r > 175) & (r < 222) & (r-g > 41) & (g-b > 39) & (b > 70)
    if not mask.any() or not floor.any():
        return 'NOT_VISIBLE', False, False
    req = TidyRequest(frame_id=meta['frame_id'], target_uv=centroid(mask), destination_uv=centroid(floor))
    views = robot.skill_views(req.frame_id)
    result = run(robot, req, Event(), views, refresh=lambda: robot.skill_views(req.frame_id))
    confirmed = False
    if result.ok:
        confirmed = verify(views, robot.skill_views(None), result.grasp['target_uv'],
                           result.grasp['destination_uv'])['confirmed']
    # Only the evaluator uses the post-execution contact oracle.
    actual = robot.state().task_success
    code = result.code if not result.ok else 'OK' if confirmed and actual else 'UNCONFIRMED'
    return code, actual, confirmed and not actual


def main(n, seed):
    rng = np.random.default_rng(seed)
    appearance = np.random.default_rng(seed+1)
    robot = OfflineRobot()
    start = perf_counter()
    try:
        for complex_scene in (False, True):
            counts = Counter()
            actual = false_accept = 0
            for i in range(n//2):
                if i % 10 == 0:
                    model, height = fixture(rng, appearance, complex_scene, i//10 % 2)
                    robot._cache_model('classic', model)
                code, placed, wrong = trial(robot, rng, height, complex_scene)
                counts[code] += 1
                actual += int(placed)
                false_accept += int(wrong)
                if (i+1)%10 == 0 or i+1 == n//2:
                    print(json.dumps(dict(complex=complex_scene, trials=i+1, outcomes=counts,
                                          placed=actual, false_accept=false_accept,
                                          elapsed_s=round(perf_counter()-start, 2))), flush=True)
            if false_accept or counts['OK'] < (0.85 if complex_scene else 0.95)*(n//2):
                raise SystemExit('randomized grasp/placement gate failed')
    finally:
        robot.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=200)
    parser.add_argument('--seed', type=int, default=1217)
    args = parser.parse_args()
    if args.trials < 2 or args.trials % 2:
        parser.error('use a positive even number of trials')
    main(args.trials, args.seed)
