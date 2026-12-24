"""Public wire invariants shared by both implementations."""
import pytest
from pydantic import ValidationError

from shared.schemas import EstopRequest, GripperRequest, StepRequest


@pytest.mark.parametrize('delta', [True, '10', float('nan'), float('inf')])
def test_step_must_be_finite_number(delta):
    with pytest.raises(ValidationError):
        StepRequest(arm='left', mode='translate', axis='x', delta=delta)


@pytest.mark.parametrize('value', [None, -1, 101, False])
def test_gripper_set_requires_valid_width(value):
    with pytest.raises(ValidationError):
        GripperRequest(arm='right', action='set', opening_mm=value)


def test_estop_must_be_explicit_boolean():
    for payload in [{}, {'active': 'off'}, {'active': 0}, {'active': False, 'arm': 'left'}]:
        with pytest.raises(ValidationError):
            EstopRequest.model_validate(payload)
