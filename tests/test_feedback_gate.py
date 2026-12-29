from threading import Event

import numpy as np
import pytest
from pydantic import ValidationError

from shared.feedback import Hold, JawReading
from shared.schemas import ActionResult, GripperRequest, ProgramGrip, ProgramResult
from sim.motion_program import Stage, _execute


def test_minimum_gap_is_an_additional_constraint():
    close = dict(type='gripper', action='close', expected_width_mm=40)
    ProgramGrip(**close, min_opening_mm=38)
    ProgramGrip(type='gripper', action='close', min_opening_mm=18)
    with pytest.raises(ValidationError):
        ProgramGrip(**close, min_opening_mm=42)
    with pytest.raises(ValidationError):
        ProgramGrip(type='gripper', action='open', min_opening_mm=20)
    gate = Hold('left', 40., 38.)
    assert gate.valid(JawReading(38., True, (2., 3.)))
    for sample in [JawReading(37., True), JawReading(40., False), JawReading(39., True, (0., 2.)),
                   JawReading(float('nan'), True), JawReading(60., True)]:
        assert not gate.valid(sample)


class SensorsOnly:
    """No model or simulation state is available to the executor."""
    def __init__(self):
        self.jaws = dict.fromkeys(('left', 'right'), JawReading(100., False))
        self.calls = []

    def live_policy(self, arm, pads, partner_loaded):
        return None

    def read_jaw(self, arm):
        return self.jaws[arm]

    def gripper(self, command, cancel, **kwargs):
        self.calls.append(command.action)
        self.jaws[command.arm] = JawReading(39., True)
        return ActionResult()

    def confirm_transfer(self, donor, receiver):
        return None


def stage(side, action, **kw):
    command = GripperRequest(arm=side, action=action)
    return Stage(side, action, np.zeros(6), command, protect=True, **kw)


def test_unconfirmed_receive_never_releases_and_gap_stops_suffix():
    for minimum, expected in [(40., 1), (38., 2)]:
        source = SensorsOnly()
        actions = [stage('left', 'close', min_opening=minimum), stage('right', 'close', receive_from='left'),
                   stage('left', 'open')]
        result = _execute(source, None, actions, Event(), ProgramResult())
        assert result.code == 'GRASP_FAILED' and result.failure_phase == 'execution'
        assert source.calls == ['close']*expected
        assert result.failed_index == expected-1


def test_receiver_evidence_is_checked_again_before_release():
    source = SensorsOnly()
    readings = iter((True, None))
    source.confirm_transfer = lambda *arms: next(readings)
    actions = [stage('left', 'close'), stage('right', 'close', receive_from='left'),
               Stage('right', 'assert_grasp', np.zeros(6), None), stage('left', 'open')]
    result = _execute(source, None, actions, Event(), ProgramResult())
    assert result.code == 'GRASP_FAILED' and result.failed_index == 3
    assert source.calls == ['close', 'close']


@pytest.mark.parametrize('other', [JawReading(100., False), JawReading(40., False, (3., 0.)),
                                   JawReading(40., None), JawReading(56., True)])
def test_segment_cannot_open_on_lost_unconfirmed_or_drifting_partner(other):
    source = SensorsOnly()
    source.jaws.update(left=JawReading(40., True), right=other)
    expected = {arm: Hold(arm, 40.) for arm in source.jaws}
    actions = [stage('left', 'open', release_to='right')]
    result = _execute(source, None, actions, Event(), ProgramResult(), guarded=expected)
    assert result.code == 'GRASP_LOST' and not result.steps and not source.calls
    # The condition is still required if the other side was already absent
    # at the start of a new request, not just after the check.
    result = _execute(source, None, actions, Event(), ProgramResult())
    assert result.code == 'GRASP_FAILED' and not source.calls
