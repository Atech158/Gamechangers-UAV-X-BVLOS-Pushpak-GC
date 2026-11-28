# OA-03 climb regression handoff

Base: `d8ce6ff`; no commit made. The climb suite originally failed four cases: critical battery with position for 2, 4 and 6 vehicles, and critical battery without GPS with supervisor forced landing.

## Cause and decision

The old assertions expected the fleet-level `CONFIRMED_LANDED_DISARMED` status after a safety stop. OA-03 introduced `needs_attention` (`src/uavx/flight/recovery_outcome.py:4-17`): a `SAFETY_` stop, operator intervention, BLOCKED/OPERATOR_OVERRIDE recovery record, or crash evidence requires attention. The climb faults request `SAFETY_RECOVERY_REQUIRED`; this alone explains these four results. The scheduler records are also copied to `recovery_states` (`src/uavx/swarm_orchestrator.py:4081-4084`), preserving independent blocked/override detection.

The per-vehicle final assessment and overall recovery verdict are distinct. Fresh, consistent landed-and-disarmed evidence is recorded at `src/uavx/swarm_orchestrator.py:4085-4088`, and an unconfirmed vehicle takes the BLOCKED path at lines 4092-4095. Even with all vehicles down, the existing OA-03 policy deliberately uses `DISARMED_ATTENTION_REQUIRED` for safety stops at lines 4109-4115; its explicit regression test is `src/uavx/tests/test_phase2f_1c_e_recovery_supervisor.py:165`. Therefore the prior fleet-level expectations are obsolete under the established OA-03 policy. Changing the normal status for forced landings would conflict with that policy and its “Recovery confirmed” logging; no flight or recovery code was changed.

The CLI checks `RECOVERY_UNCONFIRMED` first for exit 3 and uses the same attention predicate for exit 4 (`scripts/run_swarm_mission.py:378-380,401-405`), subject to the existing fault and other verification-code precedence. The CLI precedence tests cover safety stops, blocked/override recovery, crashes and exit 3 (`src/uavx/tests/test_phase1_1_first_flight.py:577`).

The updated climb assertions (`src/uavx/tests/test_phase2f_1c_b_climb.py:140,268,277`) require the safety stop, no unconfirmed vehicles, confirmed per-vehicle final states, and the attention verdict. Forced-landing and no-recommand assertions remain. This is mocked testing, not flight evidence.

## Verification

- `pytest -q src/uavx/tests/test_phase2f_1c_b_climb.py`: 34 passed; before the change 4 failed, 30 passed.
- `pytest -q src/uavx/tests/test_oa04_flight_integrity.py src/uavx/tests/test_staged_*.py`: 102 passed.
- `pytest -q src/uavx/tests/test_phase2f_1c_e_recovery_supervisor.py`: 53 passed.
- `pytest -q src/uavx/tests/test_phase1_1_first_flight.py -k cli_recovery_attention_and_precedence`: 7 passed.
- First-flight full run was attempted: `test_abrupt_process_death_ends_the_companion_heartbeat_and_is_reported_stale` cannot create its UDP socket (`src/uavx/tests/test_phase1_1_first_flight.py:492`), `PermissionError: [Errno 1] Operation not permitted` under the network sandbox. An independent run reproduced it. The interactive `test_cli_exit_codes` case timed out; a 5-second faulthandler trace showed `asyncio.run` closing its event loop at `scripts/run_swarm_mission.py:318`. The underlying cause of that hang was not established. Remaining first-flight tests were run separately; see result below.
- `pytest -q src/uavx/tests/test_phase1_1_first_flight.py -k 'not abrupt_process_death and not cli_exit_codes'`: 81 passed, 13 deselected. The deselections comprise the socket test and 12 interactive exit-code parameter cases; the noninteractive precedence tests above cover the OA-03 exit cases.
