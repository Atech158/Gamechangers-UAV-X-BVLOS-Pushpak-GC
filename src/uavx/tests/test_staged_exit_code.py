from scripts.run_swarm_mission import staged_failure_exit_code


def test_staged_failures_exit_nonzero_and_cycle_is_success():
    for reason in ('STAGED_DEGRADED', 'STAGED_COMMAND_FAILED', 'STAGED_TIMEOUT',
                   'STAGED_ABORT_HOLD', 'STAGED_SEPARATION_UNVERIFIED'):
        assert staged_failure_exit_code(reason) == 4
    assert staged_failure_exit_code('STAGED_CYCLE_ONLY') == 0
