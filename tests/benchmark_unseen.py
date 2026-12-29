"""Seeded unknown flat-topped pieces. No service, legacy actions or retries.

The private fixture sets size, mass and pose. The test caller sees an image;
only the independent scorer reads rigid-body state. This is not a VLM score.
"""
import argparse
from collections import Counter
import json
from pathlib import Path

import mujoco as mj
import numpy as np

from tests.rua_trials import OfflineRobot
from tests.test_analyze_region import analyze
from tests.test_contact_roles import _lift, _place
from tests.test_segmented_program import photo, segment


def cases(seed, count):
    rng = np.random.default_rng(seed)
    for i in range(count):
        # Generate all changes independently of measured outcomes.
        height = int(rng.integers(38, 56))
        if i % 2:
            size = [int(rng.integers(39, 61)), height]
        else:
            size = [int(rng.integers(64, 81)), int(rng.integers(35, 53)), height]
        yield dict(x=float(rng.uniform(-70, 42)), y=float(rng.uniform(72, 152)) * (1 if i % 4 < 2 else -1),
                   angle=float(rng.uniform(-42, 42)), size_mm=size, mass_g=int(rng.integers(55, 136)))


def _check(robot, frame, actions, finish='hold'):
    report = segment(robot, frame, actions, compare=True, finish=finish)
    assert not report.steps
    if not report.ok:
        return dict(ok=False, code=report.code)
    row, = report.evaluations
    return dict(ok=row['ok'], code=row['code'], payload=(row.get('grasp') or {}).get('payload'),
                failed_stage=row.get('failed_stage'), collision=row.get('collision'))


def run_case(robot, frame, image, result, snapshot, *, ordered_pair=False):
    """Select the probe geometry before either check. Never retry a failed case."""
    try:
        arm, acquire, uv = _lift(image)
    except AssertionError:
        return 'NO_VISIBLE_PATCH'
    acquire[3]['require_tracked_payload'] = True
    # Test-only A/B: same measured top axes, arm, pickup and scoring. One
    # request either specifies a stereo centre or both individual bearings.
    yaw = acquire[2]['target_rpy_deg'][2]
    aim = dict(view_yaws_deg=[yaw-45., yaw+45.]) if ordered_pair else dict(view_yaw_deg=yaw+45.)
    result.update(arm=arm, uv=uv, **aim, fixed=_check(robot, frame, acquire))
    inspect = analyze(robot, frame['frame_id'], uv, scan='always', arm=arm, **aim)
    if not inspect.ok:
        return 'SCAN_'+inspect.code
    report = inspect.inspection
    result.update(baseline_mm=report['baseline_mm'], scan_motion_s=report['motion_s'])
    if ordered_pair:
        eyes = np.array([v['origin_mm'] for v in report['views'][2:]])
        assert eyes.shape == (2, 3)
        rays = np.array(report['focus_mm'])-eyes
        bearings = np.degrees(np.arctan2(rays[:, 1], rays[:, 0]))
        result['actual_view_yaws_deg'] = bearings.round(3).tolist()
        error = (bearings-aim['view_yaws_deg']+180.) % 360.-180.
        assert np.max(np.abs(error)) < 3., (aim, bearings)
    if inspect.geometry['low_evidence']:
        result['reason'] = inspect.geometry.get('reason') or inspect.geometry.get('quality', {}).get('reasons')
        return 'LOW_EVIDENCE'
    frame = dict(frame_id=inspect.inspection['frame_id'])
    result['directed'] = check = _check(robot, frame, acquire)
    if not check['ok']:
        return 'CHECK_'+check['code']
    assert check['payload']['mode'] == 'tracked'
    picked = segment(robot, frame, acquire)
    if not picked.ok:
        return 'ACQUIRE_'+picked.code
    assert picked.grip_state[arm] == 'holding'
    snapshot()
    frame = photo(robot)
    assert frame['grip_state'][arm] == 'holding'
    close = acquire[2]
    high = np.array(picked.arm_finish[arm]['xyz_mm'])
    result['measured_lift_mm'] = round(high[2]-close['target_xyz_mm'][2], 3)
    high[2] = close['target_xyz_mm'][2]+3.
    release = [dict(close, target_xyz_mm=high.tolist()), dict(type='gripper', arm=arm, action='open'),
               dict(close, target_xyz_mm=(high+[0, 0, 65]).tolist())]
    result['recheck'] = check = _check(robot, frame, release, 'home')
    if not check['ok']:
        return 'RESUME_'+check['code']
    released = segment(robot, frame, release, finish='home')
    if not released.ok:
        return 'RELEASE_'+released.code
    assert released.grip_state[arm] == 'empty' and released.arm_finish[arm]['status'] == 'home_verified'
    return 'OK'


def _score(robot, before, lifted, record):
    """Encoder displacement alone is not proof of a lift or settled return."""
    if lifted:
        record['object_lift_mm'] = round(float((lifted[0]-before[2])*1000), 3)
    if record['code'] != 'OK':
        return
    mj.mj_step(robot.model, robot._live, nstep=350)
    d = robot.data
    drift = float(np.linalg.norm(d.joint('object').qpos[:3]-before)*1000)
    record['final_error_mm'] = round(drift, 3)
    if abs(record['object_lift_mm']-80.) > 5.:
        record['code'] = 'UNVERIFIED_LIFT'
    elif drift > 5. or np.linalg.norm(d.joint('object').qvel) >= .01:
        record['code'] = 'UNSTABLE_RETURN'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=16)
    parser.add_argument('--seed', type=int, default=80947)
    parser.add_argument('--report', type=Path)
    parser.add_argument('--ordered-pair', action='store_true',
                        help='test caller requests two bearings at -45/+45 degrees from the measured axis')
    opts = parser.parse_args()
    if not 1 <= opts.trials <= 128:
        parser.error('expected 1–128 trials')
    if opts.report and opts.report.exists():
        parser.error('choose a new report file')
    robot = OfflineRobot()
    rows = []
    try:
        for i, setup in enumerate(cases(opts.seed, opts.trials)):
            frame, image = _place(robot, **setup)
            initial = robot.data.joint('object').qpos[:3].copy()
            record = dict(index=i)
            lifted = []
            record['code'] = run_case(robot, frame, image, record,
                                      lambda: lifted.append(robot.data.joint('object').qpos[2]),
                                      ordered_pair=opts.ordered_pair)
            record['fixture'] = setup
            _score(robot, initial, lifted, record)
            print(i, record.get('arm'), record.get('fixed', {}).get('code'), record['code'], flush=True)
            rows.append(record)
    finally:
        robot.close()
    summary = dict(n=len(rows), fixed_pass=sum(r.get('fixed', {}).get('ok', False) for r in rows),
                   directed_pass=sum(r.get('directed', {}).get('ok', False) for r in rows),
                   results=dict(Counter(r['code'] for r in rows)))
    print(json.dumps(summary))
    if opts.report:
        with opts.report.open('x', encoding='utf8') as out:
            json.dump(dict(seed=opts.seed, ordered_pair=opts.ordered_pair, summary=summary, rows=rows),
                      out, ensure_ascii=False, indent=2)


if __name__ == '__main__':
    main()
