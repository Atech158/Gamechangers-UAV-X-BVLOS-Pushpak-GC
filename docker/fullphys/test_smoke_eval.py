import pytest
from smoke_one import evaluate


def clean():
    return dict(crash_events=[], ekf_events=[], max_abs_roll_deg=0, max_abs_pitch_deg=0,
                pad_distance_m=0, final_alt=0, max_alt=10, armed_once=True,
                reached_alt=True, disarmed_after_land=True)


@pytest.mark.parametrize('field,value', [
    ('crash_events', ['Crash']), ('ekf_events', ['EKF lane switch']),
    ('max_abs_roll_deg', 40), ('pad_distance_m', 3), ('final_alt', 1),
    ('max_alt', 16), ('max_abs_pitch_deg', 31), ('armed_once', False),
    ('reached_alt', False), ('disarmed_after_land', False),
    ('pad_distance_m', None),
])
def test_failure(field, value):
    state = clean()
    state[field] = value
    assert evaluate(state)


def test_clean():
    assert evaluate(clean()) == []
