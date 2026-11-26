# P1.3 fleet safety — PARTIAL

Offline binding work is complete; ten-aircraft safe operation and the phase acceptance are not established. No simulator, ports, or aircraft were used. Source: c629a393605b24b91d71832cc5217a9d10dca4b5 on dev/codex-p1x, with uncommitted changes; .git is read-only. P1.2 remains offline complete and runtime pending.

## Concrete gaps and findings

- The binding limit was six. It is now ten; selection already checks names, sysids and numeric MAVLink port collisions, including against parked entries. The limit is not a safety approval.
- The existing altitude planner requires unique layers with a 3.9 m error budget and defaults to 5 m spacing. The first-flight configuration permits at most 40 m: ten layers from 20 m at 5 m spacing require 65 m and are rejected. Even starting at its 15 m floor with the 3.9 m budget requires 50.1 m. Raising the ceiling or reducing the error budget would weaken existing constraints and was not done.
- Existing launch waves and landing scheduler do not alone establish 20 m throughout transitions. With separation enforcement the existing preflight checks whole horizontal tracks with error margin. The example manifest's 6 m pad spacing is rejected; staggering alone does not make these simultaneous airborne tracks safe.
- A feasible ten-UAV plan within the ceiling, its configuration and execution, staggered launch and recovery demonstrated against all airborne pairs, and stepped fault rehearsal remain unimplemented. A binding count test does not establish these. No ten-vehicle runtime telemetry or safe separation acceptance exists.
- The card references policies/AGENT_CONSTITUTION.md, but that file was absent from the supplied package. The supplied competition rules were reviewed: 20 m applies to all airborne pairs including near ground; written organizer provenance remains unresolved. Runtime requires P1.2 live acceptance, RC1 provenance, W-DISARM-01, W-E-D1-01, and run-specific authorization and pinned configuration.

## Verification

See [targeted test log](evidence/P1.3_targeted_tests.txt): 145 passed, 0 failed. The added evaluation-parameter test verifies that R_SAFE changes the track refusal and R_COMM changes both mission communications ranges, through load_evaluation_params and apply_evaluation_params. New offline tests verify ten distinct identities, duplicate sysid and port rejection, the altitude-ceiling refusal, and close-track refusal. Existing selection tests were updated for the intentional limit change; their refusal assertions now check eleven. No full suite was run. Tests do not prove ten-aircraft execution, a fault rehearsal, or live acceptance.

SHA-256 of tested files:

- src/uavx/flight/uavsim_binding.py: 8afd823ec71b13d3247e8dafeb08957743bb4cfde43117539928f5d24a75f50d
- scripts/run_swarm_mission.py: f12332ab356cc884f80ee132ee483f0b13278121ce7b4457e08b24dd8eb08191
- src/uavx/tests/test_phase1_3_fleet.py: 43fe24e31a76728a9010633f8bfeebf165282d007eee0420f85f06ffdcd9875c

Next: design and implement a fail-closed ten-aircraft horizontal-corridor plan compatible with the 40 m ceiling and existing safety gates, then exercise its actual execution with stepped fake vehicles and fault injection. Do not perform runtime work until its prerequisites and authorization are met.
