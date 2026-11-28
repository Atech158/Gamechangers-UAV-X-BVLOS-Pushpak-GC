# P1.10 staged simulation plan — BLOCKED

No simulation is authorized by this document. Both stages are **not ready**: the current planner rejects the official apron and staged/fan-out execution terminates at `STAGED_CYCLE_ONLY` before search. A passing construction in staged mode would not establish fleet-route, relay, budget, or interrupted-return validation. The generator's official pad layout starts at (-606, -15) m with 6 m spacing, six pads per row and a second row 6 m west.

## Stage A — integration smoke

Intended: at least 3 UAVs, minimal blank world with at least two planted ArUco POIs, two searchers and one relay; verify fan-out, search, in-place confirmation at 15 m, multi-hop GCS report, battery monitoring and recovery. Config, planted scene, exact invocation and wall time are **not established**; do not launch. Pass requires all those stages plus validated route separation, battery and reporting evidence. Abort on any safety gate, separation, communications, localization, battery or watchdog failure.

## Stage B — ten-UAV official 1 km world

Intended: ten UAVs with official generator manifest, extent from manifest, organizer parameters loaded at runtime, same mission chain. Config, exact invocation and wall time are **not established**; do not launch. Apply Stage A pass and abort criteria and show ten-vehicle plan budget, relay connectivity and interrupted-return validation.

Final acceptance also requires P1.5, P1.7, P1.8 and P1.9 passes; Stage A may precede them once its own prerequisites pass. Before either stage, an operator must prepare pinned binaries and configuration, acquire the exclusive slot, perform the busy check and flight gates, and use a cleanup trap and evidence directory. The requested pipeline scripts have not been created: neither stage has an accepted configuration or validated mission lifecycle to bind them to. No command is supplied that could be mistaken for a validated launch procedure.

## Required engineering work

The existing complete-route validator includes the pad-to-route segment and rejects adjacent official pads as violating 22 m. A safe solution needs a validated time-dependent transition from the fan-out schedule to search and validated interrupted returns from all relevant states, including transitions and grounded obstacles. It must preserve the live 20 m guard and the planner's 22 m margin; merely treating launch as separated or skipping the checks is insufficient. Then integrate staged departure with the validated search/relay/reporting/recovery lifecycle, exercise it offline and rerun the phase regressions. The smallest safe change cannot yet be established without proving this combined transition and return model.

## Offline integration status

The fan-out constructor now rejects the explicitly requested fleet-route and low-altitude verification combination, closing a bypass of the existing planner gate. This does not integrate search with fan-out. The fan-out executor waits for commands to complete, but does not yet establish the required fresh, stationary holding-point barrier for search; recovery currently falls back to direct guarded return to pad rather than first returning each vehicle to its hold. A safe implementation must prove and execute both legs and account for the landing queue before either stage can be marked ready. The existing test fakes include a kinematic backend, but an end-to-end fan-out mission dry run is not meaningful until that lifecycle is implemented.
