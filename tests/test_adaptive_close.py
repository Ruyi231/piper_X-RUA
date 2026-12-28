"""One local close consumes a stream of measurements, not a predicted width."""
from threading import Event

import pytest

from shared.feedback import JawReading
from shared.grip_control import AdaptiveClose
from shared.schemas import GripperRequest, StepRequest
from tests.rua_trials import OfflineRobot


def test_force_only_can_limit_squeeze_but_must_not_claim_bilateral_contact():
    control = AdaptiveClose(3.5, 9.5)
    sample = JawReading(41., None, force_n=2.)
    for _ in range(159):
        assert control.update(sample, 0., .002) is None
        assert 0 < control.effort_n <= 3.5
    assert control.update(sample, 0., .002) == 'unconfirmed'
    assert not sample.supports()
    # With an independent confirmation, no separate pad transducers are required.
    control = AdaptiveClose(3.5, 9.5)
    for _ in range(32):
        result = control.update(JawReading(15., True, force_n=3.), 0., .002)
        if result:
            break
    assert result == 'stable_contact' and control.stable_s >= .020


def test_one_sided_stall_never_arms_hold_and_does_not_ramp_to_full_squeeze():
    control = AdaptiveClose(3.5, 9.5)
    unilateral = JawReading(63.51, False, (2.667, 0.))
    for _ in range(159):
        assert control.update(unilateral, 0., .002) is None
        assert control.effort_n <= control.align_n
    assert control.update(unilateral, 0., .002) == 'one_sided'
    assert not control.stable_s


@pytest.mark.parametrize('sample', [JawReading(float('nan'), True), JawReading(40., True, force_n=float('inf')),
                                    JawReading(40., True, (2., -1.))])
def test_invalid_feedback_is_not_success(sample):
    assert AdaptiveClose(3.5, 9.5).update(sample, 0., .002) == 'invalid_feedback'


def test_lost_contact_or_motion_resets_dwell():
    controller = AdaptiveClose(3.5, 9.5)
    for _ in range(27):
        assert controller.update(JawReading(40., True), 0., .002) is None
    assert controller.stable_s > 0
    assert controller.update(JawReading(40., True), 6., .002) is None
    assert not controller.stable_s
    assert controller.update(JawReading(40., False), 0., .002) is None
    assert not controller.stable_s and controller.effort_n <= controller.align_n


def test_contact_completes_before_empty_stroke_and_reports_empty_on_miss():
    robot = OfflineRobot()
    try:
        close = GripperRequest(arm='left', action='close')
        report = {}
        result = robot.gripper(close, Event(), feedback=report)
        assert result.code == 'GRASP_FAILED' and report['outcome'] == 'empty'
        assert robot.state().left.jaw_mm < .1
        empty_s = robot.data.time
        robot.reset('single_pick_place')
        assert robot.step(StepRequest(arm='left', mode='translate', axis='z', delta=-100), Event()).ok
        start = robot.data.time
        report = {}
        assert robot.gripper(close, Event(), require_load=True, feedback=report).ok
        assert robot.data.time-start < empty_s
        assert robot.state().left.jaw_mm == pytest.approx(40., abs=.5)
        assert report['stable_ms'] >= 20 and report['outcome'] == 'stable_contact'
        assert robot.read_jaw('left').supports()
    finally:
        robot.close()


def test_sustained_overload_stops_before_hold():
    controller = AdaptiveClose(3.5, 9.5)
    for _ in range(4):
        assert controller.update(JawReading(35., True, (18., 3.)), 0., .002) is None
    assert controller.update(JawReading(35., True, (18., 3.)), 0., .002) == 'overload'
