# PROVISIONAL — pending organizer written confirmation

Current status: DONE under C1. See the final continuation below. Earlier entries
are historical and their BLOCKED findings have been resolved.

Historical status: BLOCKED. The flight procedure was not implemented. The CLI refuses before
arming with exit code 2. The copied configuration is a first-flight baseline,
not an approved measurement route or an authorization to fly.

Completed: socket-free conservative summary arithmetic and focused synthetic
unit tests. `a_min_mps2` is the smaller of the minimum equivalent deceleration
and the minimum measured mean. Nonpositive effective braking distance and
invalid samples are rejected; any missing EKF variance makes uncertainty
unavailable. The p95 uses the nearest rank across both decision-age samples.

Open work before SITL use:

- Identify or implement the staged executor and its exact hold/abort dispatch;
  this checkout has an existing short-hop dispatch to backend `hold`, but no
  `staged_geometry` or staged executor to establish equivalence.
- Implement and validate the full mission lifecycle through existing strict
  pre-arm, pins, heartbeat/lease, speed configuration, supervision and guarded
  recovery. Verify the stopping margin and geometry for all armed aircraft,
  including disarmed aircraft as physical obstacles, using organizer R_SAFE.
- Capture timestamped, source-specific position/velocity samples and command
  send time, first deceleration, stopping point, cross-track error, and EKF
  variance, with appropriate freshness and degraded-EKF/GPS gates. The current
  interface updates a shared autopilot clock from several message types and
  does not expose EKF horizontal variance.
- Add real trial execution, the aborted-return trial, complete raw JSON and
  exit handling. Validate configuration, route clearance, simulation timing,
  and runtime. Do not derive a flight deceleration from WP_ACC.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py` — 10 passed. No SITL or
sockets used. No commit made.

## 2026-11-27 continuation

STATUS: BLOCKED by a safety-code contradiction; measurement flight remains
unimplemented and the CLI still refuses before arming (exit 2). D1 requires
hold on stale telemetry during the combined arm/takeoff call, while the required
existing safety path explicitly treats stale position as uncommandable:
`src/uavx/swarm_orchestrator.py:1121`, `:1185-1187`, and `:1267-1271`.
The fleet dispatch gate at `:1137-1138` also rejects hold on stale position.
I inspected the monitored climb and its cooperative abort path; calling hold
outside this gate would bypass existing safety logic, which the request forbids.
A decision on this conflicting case is needed before implementing the flight.

Read-only D4 progress: LOCAL_POSITION_NED now exposes position and velocity
host monotonic receive times; GPS_RAW_INT exposes satellite count and host
receive time alongside the existing FIX_n value; EKF_STATUS_REPORT exposes
flags, horizontal variance and host receive time. All added fields default to
unknown. Existing GPS representation is retained for the pre-arm and supervisor
consumers. No flight commands were added or changed.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health'` — 12 passed, 25 deselected.
`git diff --check` passed. No sockets, SITL, or commit.

Open: resolve stale-position hold versus the dispatch gate; implement and test
the 1-UAV lifecycle and five trials, actual send timestamps, health gates,
raw and D5 artifacts, exit codes, and a socket-free end-to-end fake backend.
Runtime and a working SITL command cannot yet be established.

## 2026-11-27 A1 continuation

STATUS: INCOMPLETE. A1 resolves the earlier stale-position contradiction; that
prior BLOCKED finding no longer applies. The CLI continues to refuse flight
before arming. The real lifecycle, trials, and socket-free end-to-end flight
remain unimplemented; no SITL command or runtime can yet be recommended.

Added `write_measurement` to the measurement script. It validates five ordered
horizontal trial summaries and separately includes a climb-abort observation
in the maximum processing and command-response latencies. It writes the D5
fields and hashes the exact raw JSON bytes. It is an artifact helper only; it
does not validate that its caller acquired the observations safely. In
particular, the future caller must collect all required raw timestamps, the
climb-abort samples, and a 10-second drift observation before invoking it.
No operational measurement has been created.

A1 implementation detail: the existing orchestrator `_interrupt_climb` calls
`_stop_climb_task` before `_dispatch(..., "hold", Owner.CLIMB)` (see
`src/uavx/swarm_orchestrator.py`); the cooperative wait belongs in processing
delay. The backend queues the actual `send_position_target_enu` through its
command worker, so a timestamp at entry to `_dispatch` alone is not the actual
send time. Capture the send at the underlying call without changing flight
commands and include the full gated path. Use the existing monitored lifecycle
and fail closed on degraded health; do not send hold on stale position.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget'` — 14 passed,
25 deselected. `git diff --check` passed. No sockets, SITL, or commit.

## 2026-11-27 further continuation

STATUS: INCOMPLETE; no new contradiction was established. The CLI still
refuses before arming. No flight or fake end-to-end execution has been added.

Added read-only `pos_boot_time_s` from each LOCAL_POSITION_NED message, because
`autopilot_time_s` is shared by several message types and cannot identify the
clock associated with a velocity sample. Added `analyze_horizontal_trial`, a
standalone helper that checks distinct sample timestamps, derives along-track
deceleration in simulation time, measures host-time decision/send/response,
and requires a ten-sim-second drift observation. The helper has not been
integrated into a collector or validated against flight; its stop definition
and measurement uncertainty still need review before operational use. It must
not be treated as a completed flight tool.

Still required: validated pre-arm and route, the monitored climb interruption
at 10 m and resumption, actual gated hold-send capture, live freshness and
health gates, four departures plus return, guarded recovery and disarm
confirmation, exit codes, fake-backend end-to-end test, and SITL command and
runtime. Existing first-flight config selects native RTL: the measurement
must instead use guarded return-to-spawn as requested. A1's stale-data behavior
must be implemented without bypassing the established failsafes.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer'` —
15 passed, 25 deselected. `git diff --check` passed. No sockets, SITL, or commit.

## 2026-11-27 health and recovery continuation

STATUS: INCOMPLETE. No uncovered contradiction was established. The CLI still
refuses before arming; there is still no live or fake end-to-end execution.
Changed `config/brake_latency_1uav.yaml` from native RTL to the existing guided
return-to-spawn mode required by the measurement specification. Added
`health_problems`, a fail-closed check for fresh host receive timestamps, 3D
GPS fix and known satellite count, required EKF attitude/velocity/absolute
horizontal position flags, forbidden constant-position/uninitialized/GPS
glitch flags, and known finite nonnegative horizontal variance. It is not yet
called by a flight controller, and its freshness threshold must be explicitly
selected and applied by that controller. No variance magnitude limit is
invented here; the existing failsafe and EKF flags remain necessary.

The manifest selection API treats string `"1"` as the count of lowest-index
vehicles rather than sysid 1; the future caller must pass an explicit list
such as `["1"]` and reject a manifest with any other vehicle. The existing
`ShortHop` rejects a leg longer than `max_leg_m` (default 60 m), so route
validation must explicitly configure the measurement leg length rather than
assuming the baseline 40 m hop validates a 100 m route.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health'` — 16 passed, 25 deselected. `git diff --check` passed. No sockets,
SITL, or commit.

## 2026-11-27 collector continuation

STATUS: INCOMPLETE. The executable still refuses before arming. No uncovered
code contradiction has been established, and no SITL or sockets were used.

Added a bounded read-only LOCAL_POSITION_NED sample history with host receive
and source boot timestamps, ENU position/velocity and the latest EKF variance;
D4 health messages now require the autopilot component when source identity is
available. Added `analyze_climb_abort`, which checks distinct source times and
finds the first vertical deceleration over 0.3 m/s². The D5 writer now verifies
climb timestamps and samples and includes climb telemetry age and uncertainty
in its maxima. Added `measure_horizontal_leg`, which runs against an abstract
supervised/gated session, waits for two simulated seconds at commanded speed,
uses a session-supplied actual hold-send timestamp, and observes drift for ten
simulated seconds. A socket-free fake session exercises five leg collections
and D5 artifact hashing. It is not a fake of the full orchestrator lifecycle.

Still required: implement the real session and wire it into the existing
first-flight orchestrator; validate the whole route before arm; implement the
climb-abort hook using `_interrupt_climb` and capture the actual MAVLink send,
including samples while the cooperative abort drains; implement A1 degraded
handling and guarded recovery/disarm confirmation; expose correct CLI exit
codes and revisions; test the entire fake-backend lifecycle and refusals; and
provide a reviewed command and runtime. In particular, the abstract session's
`check` and `hold` must be implemented with the existing command gate and must
not send hold on stale data. The sample history is bounded; detect any missed
samples rather than silently treating an incomplete trace as valid. The
collector and its stop definition still need flight-specific review.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health or collector'` — 18 passed, 25 deselected. `git diff --check` passed.
No commit made.

## 2026-11-27 adapter continuation

STATUS: INCOMPLETE. No uncovered contradiction was established. The CLI still
refuses before arming; these new helpers are not connected to a flight run.

Added `OrchestratorSession`, which calls the existing `_commandable` and
`_dispatch` gates, latches degraded health, checks health again at the actual
MAVLink position-target send, and detects loss from the bounded position
sample queue by sequence number. Its temporary send wrapper needs integration
review for concurrent supervisor commands before live use. The raw position
samples now include the contemporaneous GPS/EKF values and receive times.
Added a route validator for the one-vehicle world, required first-flight gates,
20 m layer, guarded recovery and straight leg within the configured geofence;
it invokes the existing ShortHop path check. Added `measure_climb_abort` around
the existing `_interrupt_climb`, and `measure_all_horizontal_trials` with
four departures and a return gate at 80 m. These helpers have socket-free unit
coverage, not a complete fake orchestrator flight.

Still required: integrate the adapter, climb abort and horizontal procedures
into the actual `SwarmOrchestrator.run` lifecycle; ensure A1's stale/degraded
behavior during the combined takeoff preserves its already-cleared target
without weakening existing failsafes; safely resume to 20 m after the climb
abort; supervise all movement and return; verify guarded recovery and disarm;
implement CLI exits/revision evidence and the full fake-backend end-to-end
case. The real MAVLink send wrapper and the sample collector require a review
of concurrency, sample cadence, and stop-point criteria. Do not enable the CLI
until those are resolved. SITL command and runtime remain unavailable.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health or collector or orchestrator_session or climb_abort or
measurement_route'` — 22 passed, 25 deselected. `git diff --check` passed.
No SITL, sockets, or commit.

## 2026-11-27 position-uncertainty contradiction

STATUS: BLOCKED. The CLI refuses before arming (exit 2). The requested D5
`position_uncertainty_max_m` requires a physical distance, but the D4 source
specified in `src/uavx/flight/ardupilot_interface.py:765`
(`EKF_STATUS_REPORT.pos_horiz_variance`) is not a position variance in m² for
ArduPilot EKF3. ArduPilot's EKF3 `getVariances` computes `posVar` as the square
root of a normalized innovation test ratio, and its EKF status report sends
that value as `pos_horiz_variance`. Primary sources:
https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp
and https://firmware.ardupilot.org/coverage/libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp.gcov.html
The exact pinned simulator binary's version has not been inspected. The EKF
source separately computes a real covariance-derived position uncertainty,
but this checkout does not expose that value or establish an approved method
of obtaining it. GPS fix, satellite count, and the normalized test ratio do not
establish a conservative positional error bound in metres. A decision or
verified source of physical uncertainty is needed; inventing a scale factor or
assuming GPS accuracy is an EKF uncertainty bound would violate D4/D5.

Corrected the earlier unsafe inference: `summarize_trials` no longer takes a
square root of the normalized EKF metric as metres. It requires an independent
`position_uncertainty_m`; absence leaves the D5 value unavailable. The writer
also requires this physical measurement for the climb abort. Synthetic tests
explicitly supply a synthetic uncertainty. No operational budget was emitted.

Prepared but NOT validated for flight: a measurement-specific orchestrator
subclass and a default-no-op climb-supervisor hook, plus a draft CLI lifecycle.
The CLI is explicitly gated before configuration or connection. The draft
still needs end-to-end fake-backend testing and careful review of abort,
supervision, A1 degraded handling, the MAVLink send wrapper, recovery, output
and exit paths after the physical uncertainty source is decided. Do not invoke
`_run_unverified_measurement` directly.

Focused verification before the additional climb regression: `timeout 300
python3 -m pytest -q src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health or collector or orchestrator_session or climb_abort or
measurement_route or uncertainty'` — 24 passed, 25 deselected. `git diff
--check` passed. No SITL, sockets, or commit. No working SITL command or
reliable runtime can be stated while the measurement is gated.

Additional regression: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_phase2f_1c_b_climb.py
src/uavx/tests/test_staged_brake_latency_summary.py` — 52 passed, 4 failed.
The four existing climb tests expect `CONFIRMED_LANDED_DISARMED` after critical
battery safety stops, while the current existing recovery accounting reports
`DISARMED_ATTENTION_REQUIRED` through `needs_attention`. The sole change to
`src/uavx/swarm_orchestrator.py` is a default-false hook before the existing
interruption, so it does not change the base orchestrator's result. Do not
change recovery accounting to satisfy those expectations. A separate `-x` run
was interrupted after the failures were identified.

## 2026-11-27 uncertainty refusal verification

STATUS: BLOCKED by the physical uncertainty source described above. D5 requires
`position_uncertainty_max_m`; the allowed D4 telemetry at
`src/uavx/flight/ardupilot_interface.py:754` and `:763-765` provides GPS fix,
satellites, EKF flags and an innovation ratio, but no confirmed physical
position uncertainty in metres. Neither `analyze_horizontal_trial` nor
`analyze_climb_abort` produces an independent uncertainty value. The writer at
`scripts/staged_brake_latency_test.py:684` and `:700-701` therefore cannot
produce a valid budget from the actual observations. The existing
`ground_truth_guard` at `src/uavx/safety/flight_pins.py:127-136` also excludes
simulator-internal truth files. A verified, authorized source and definition
of a conservative uncertainty in metres is needed; do not interpret the EKF
innovation ratio as metres. The CLI stays gated before arming.

Added a socket-free regression confirming that absent independent uncertainty
in either a horizontal trial or the climb abort causes the writer to refuse
without emitting files. Focused verification: `timeout 300 python3 -m pytest
-q src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health or collector or orchestrator_session or climb_abort or
measurement_route or uncertainty'` — 26 passed, 25 deselected. `git diff
--check` passed. No sockets, SITL, or commit. Real execution, full lifecycle
fake test, reviewed SITL command and runtime remain open.

## Continuation: failsafe and lifecycle-result verification

STATUS: BLOCKED by the same unresolved physical-uncertainty contradiction.
The D4 read-only telemetry fields at `src/uavx/flight/ardupilot_interface.py:754`
and `:763-765` do not provide the physical metre-valued bound required by D5;
`scripts/staged_brake_latency_test.py:634-638` and `:692-693` require an
independent value, and neither real collector supplies one. Treating the EKF
innovation ratio as metres would fabricate the stopping margin. The CLI remains
gated before arming. The previously described unverified lifecycle must not be
called directly, and the remaining implementation and integration work in the
earlier entries remains open.

Fixed a separate draft safety issue: the climb health deferral now preserves
independent return, landing, takeover and link supervisor decisions. The
GPS-hold deferral also records the existing failsafe event and applies only to
GPS, forwarding other decisions to the base supervisor. Added socket-free
tests for these decisions, the post-recovery artifact path with synthetic
observations, and exit codes 2/3/4/5. This result-path fake is not a full fake
backend or proof that the flight lifecycle is functional.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or
health or collector or orchestrator_session or climb_abort or
measurement_route or uncertainty or climb_degradation or execute_measurement
or gps_hold_deferral'` — 39 passed, 25 deselected. No SITL, sockets, or commit.
A working command and reliable runtime remain unavailable.

## Continuation: straight-leg steady-speed gate

STATUS: BLOCKED. The required physical uncertainty in metres remains unavailable
from the D4-only telemetry inputs: `src/uavx/flight/ardupilot_interface.py:754`
and `:763-765` expose GPS fix/satellite count and the EKF innovation ratio, not
a physical position-error bound. The existing `position_error_m` at
`src/uavx/flight/fleet_safety.py:42` is explicitly an assumption, not a
measured bound; substituting it into D5 would misrepresent the result. The
artifact writer requires a physical input at
`scripts/staged_brake_latency_test.py:640` and `:696`. The flight CLI remains
disabled, and all outstanding lifecycle and full fake-backend work described
above remains open. A verified authorized uncertainty source is still needed.

Corrected the horizontal collector's steady-speed gate: the velocity vector
must be within 0.3 m/s of the straight-leg command for two seconds, so a
vehicle moving sideways at the commanded scalar speed cannot trigger hold.
Added a socket-free regression using lateral motion followed by straight flight.
Focused tests (same selection as the preceding entry): 40 passed, 25
deselected under `timeout 300`; `git diff --check` passed. No SITL, sockets,
or commit. A working SITL command and reliable runtime remain unavailable.

## Continuation: finite motion data gate

STATUS: BLOCKED by the same D4/D5 physical-uncertainty contradiction. The
receiver at `src/uavx/flight/ardupilot_interface.py:754-765` provides an EKF
innovation ratio and GPS health values, but no physical uncertainty in metres.
The `position_error_m` in `src/uavx/flight/fleet_safety.py:42` is explicitly
assumed, so it cannot substantiate the measured D5 bound. The CLI remains
disabled; real flight integration and the full fake-backend flight test remain
unfinished, as do the SITL command and runtime.

The draft session now checks finite position and velocity with each health gate,
and checks the actual queued hold coordinates at the send interception too.
This prevents a fresh but non-finite sample from authorizing movement or a
hold, including when the value degrades after dispatch. Added socket-free
regressions for GPS, position, velocity, and target degradation before send.
Focused verification, using the previous selection under `timeout 300`:
43 passed, 25 deselected. `git diff --check` passed. No SITL, sockets or commit.

## Continuation: five-trial fake backend integration

STATUS: BLOCKED. D4's allowed telemetry contains an EKF innovation ratio and
GPS health, not the physical position uncertainty in metres required by D5
(`src/uavx/flight/ardupilot_interface.py:754-765`). The only existing
`position_error_m` (`src/uavx/flight/fleet_safety.py:42`) is explicitly
assumed. A verified, authorized physical uncertainty source is needed before
enabling the CLI and producing a real D5 budget.

Added a socket-free test that uses the actual `OrchestratorSession`, five-leg
collector, command-send interception and D5 writer with a stepped fake motion
backend. It checks four departures, the return hold at least 80 m from the pad,
and the raw artifact hash. The test explicitly supplies synthetic uncertainty
and a synthetic climb observation. It does not exercise the actual full
orchestrator preflight, climb, recovery or disarm lifecycle; that requested
end-to-end test and real flight execution remain open. The CLI remains gated.
Focused tests, using the previous selection plus `fake_backend_five_trials`
under `timeout 300`: 44 passed, 25 deselected. `git diff --check` passed.
No SITL, sockets or commit. A working SITL command and runtime remain open.

## Continuation: measurement pre-arm gate regression

STATUS: BLOCKED. D5 requires physical position uncertainty in metres, while
the D4 sources at `src/uavx/flight/ardupilot_interface.py:754-765` provide
GPS health and an EKF innovation ratio, not that bound. The alternative at
`src/uavx/flight/fleet_safety.py:42` is explicitly assumed. The entry point
remains disabled; real execution, the complete fake-backend lifecycle, a
working SITL command and runtime remain open.

Added socket-free tests of the measurement subclass's pre-arm composition:
base pre-arm / flight-pin failures remain failures, and measurement-health
failure is appended when base pre-arm succeeds. These tests mock the base
gate; they do not replace full preflight or lifecycle verification. Focused
tests using the preceding selection plus `measurement_prearm` under
`timeout 300`: 48 passed, 25 deselected. `git diff --check` passed. No SITL,
sockets or commit.

## Continuation: queued sample freshness

STATUS: BLOCKED by the D4/D5 uncertainty mismatch: the read-only telemetry at
`src/uavx/flight/ardupilot_interface.py:754-765` does not provide a physical
position-uncertainty bound in metres, and the existing bound in
`src/uavx/flight/fleet_safety.py:42` is explicitly assumed. The CLI remains
gated. Real lifecycle execution, full fake-backend lifecycle coverage, a SITL
command and expected runtime remain open.

The session now checks each queued sample against the current host monotonic
clock as well as its capture-time health. An old sample cannot prove arrival
or authorize a subsequent leg merely because the latest telemetry is fresh;
the session latches degraded. Added a socket-free stale-backlog regression.
Focused tests using the previous selection under `timeout 300`: 49 passed,
25 deselected. `git diff --check` passed. No SITL, sockets or commit.

## Continuation: source recheck

STATUS: BLOCKED. Rechecked the source and the D5 writer: the raw position
history at `src/uavx/flight/ardupilot_interface.py:710-723` has no physical
uncertainty field; `:754-765` exposes GPS health and EKF innovation ratio;
`src/uavx/flight/fleet_safety.py:42` explicitly labels its position error
assumed. The writer at `scripts/staged_brake_latency_test.py:663` and `:719`
requires a physical metre-valued uncertainty for the horizontal and climb
observations. The decisions do not specify an authorized way to obtain that
value. No safe conversion or measured replacement was established, so the
entry point remains gated and no real artifact or flight is claimed.

No code was changed in this continuation. `git diff --check` passed; focused
tests were last run in the preceding continuation (49 passed, 25 deselected).
The full fake-backend lifecycle, real integration, SITL command and runtime
remain open. No SITL, sockets or commit were used.

## 2026-11-27 A2 continuation

STATUS: BLOCKED. A2 resolves the earlier uncertainty objection. The CLI now
attempts the measurement lifecycle with explicit SITL flags and keeps the
existing flight-pin gate. The executable cannot pass that gate in this
uncommitted worktree: `src/uavx/safety/flight_pins.py:93-95` rejects any dirty
`src`, `scripts`, or `config` files, while this task explicitly forbids a
commit and requires this implementation in this worktree. No bypass was
added. A later authorized clean committed revision and matching pins are needed
for an actual SITL run.

Added a configured 1.5 m ASSUMED position uncertainty and
`position_uncertainty_source: ASSUMED_CONFIG`; no EKF ratio is converted to
metres. Configures a strict EKF ratio limit of 1.0, and requires six or more
satellites. The CLI loads and validates these measurement settings and invokes
the draft measurement orchestrator after the existing pins checks. Camera and
RTF supervision are initialized in the measurement hop. This is still not a
validated complete implementation: the requested full fake-backend lifecycle
covering actual preflight, climb interruption, all trials, guarded recovery,
and disarm has not been built; the five-leg fake and the lifecycle-result fake
remain separate. Stale-trial INVALID artifact reporting also remains open.
Do not treat the focused tests as evidence of flight readiness.

Exact intended command after a clean authorized revision, valid simulator,
manifest and matching pins are available (not run here):

```
python3 scripts/staged_brake_latency_test.py --config config/brake_latency_1uav.yaml --sim-mode sitl --flight-backend ardupilot --uavsim-manifest /tmp/uavsim/rescue/manifest.json --flight-pins /tmp/uavsim/rescue/brake_flight_pins.json --log-dir /tmp/uavsim/rescue/brake_measurement --vehicles 1 --trials 4
```

Expected runtime cannot be established until the lifecycle is validated; the
five 10-second drift observations alone require at least 50 simulated seconds,
plus preflight, movement, climb and recovery. No SITL, sockets, or commit.
Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'brake or summary or
parses_autopilot_time or exposes_braking_health or budget or analyzer or health
or collector or orchestrator_session or climb_abort or measurement_route or
uncertainty or climb_degradation or execute_measurement or gps_hold_deferral or
fake_backend_five_trials or measurement_prearm or cli_dispatches'` — 51 passed,
25 deselected. `git diff --check` passed.

## 2026-11-27 lifecycle and A2 landing continuation

STATUS: BLOCKED by a code contradiction affecting A2 Q1. The requested unchanged
`return_to_spawn_guarded` implementation in `src/uavx/flight/guarded_rts.py:372-377`
flies to the pad at its transit altitude (20 m in this profile), then immediately
calls `_land_and_confirm`, which enters LAND at `:300-304`. There is no GUIDED
pad-column descent to approximately 3 m. Passing `return_alt_m=3` instead does
not solve this: it makes the existing transit command a diagonal descent from the
current location to the pad, rather than a transit at the layer followed by a
validated pad-column descent. The socket-free
`test_guarded_return_current_handover_altitude` demonstrates both paths.
Changing the guard to add the handover would require a flight-code change beyond
the expressly allowed D4 read-only additions; duplicating the guarded recovery
in the measurement tool is also forbidden. An allowed recovery implementation
change (or an already compliant guarded-return API) is needed. The CLI refuses
before arming rather than conducting the prohibited landing; no existing safety
gate has been bypassed.

Completed this continuation: a socket-free synthetic backend now drives the
actual orchestrator lifecycle through first-flight preflight (with external
pins, camera and backend replaced by fakes), the cooperative climb abort, the
five measured horizontal stops, and recovery/disarm confirmation, and produces
a hash-bound D5 artifact. Separate fake lifecycle tests inject stale position
during climb and during a leg, verify no new measurement hold and no further
trial, and verify INVALID raw evidence without a budget. Added incremental raw
trial recording and preservation of invalid climb and horizontal observations;
existing artifacts cause CLI refusal before flight. The fake recovery does not
model the internal real guarded-return LAND transition; the separate real-guard
kinematic test above exposes the A2 mismatch.

Focused test command: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_lifecycle.py
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'staged_brake or
parses_autopilot_time or exposes_braking_health'` — 56 passed, 25 deselected.
No sockets, SITL or commit were used. The full lifecycle test supplies synthetic
pins and dynamics and is not flight evidence.

Intended SITL command once the landing conflict is resolved, the CLI gate is
removed, and an authorized clean revision and matching pins exist:

```
python3 scripts/staged_brake_latency_test.py --config config/brake_latency_1uav.yaml --sim-mode sitl --flight-backend ardupilot --uavsim-manifest /tmp/uavsim/rescue/manifest.json --flight-pins /tmp/uavsim/rescue/brake_flight_pins.json --log-dir /tmp/uavsim/rescue/brake_measurement --vehicles 1 --trials 4
```

Expected runtime is unverified: approximately 5–15 minutes wall time at a
sustained RTF of at least 0.5, plus any delayed preflight or recovery. The five
drift windows alone require 50 simulated seconds.

## 2026-11-27 guarded-return composition recheck

STATUS: BLOCKED by the A2 recovery contradiction above, not by position
uncertainty or flight pins. Rechecked `ArduPilotFlightInterface.return_to_spawn_guarded`
(`src/uavx/flight/ardupilot_interface.py:1254-1259`) and its backend caller
(`src/uavx/flight/ardupilot_async_backend.py:515-520`): the only configurable
altitude is the common return/transit altitude. The normal guard enters LAND
after reaching that altitude at the pad (`src/uavx/flight/guarded_rts.py:372-377`,
`:300-304`), and there is no handover callback or guided pad-descent phase to
compose. A kinematic run at `return_alt_m=20` entered LAND at 20 m; setting it
to 3 m issued the first target `(-356, -15, 3)` from `(-290, 15, 20)`, a
diagonal transit and descent. Pre-positioning separately would recreate part
of guarded recovery and would not fix interrupted or degraded recovery, so it
does not satisfy the required unchanged, reusable safety path. No flight module
or recovery gate was weakened. The measurement CLI remains fail-closed.

Improved evidence independently of the blocker: added a socket-free test of the
real async backend confirming speed configuration precedes takeoff and that
`force_arm=False` reaches the interface. If degradation prevents the climb
collector from ever starting, its invalid artifact now records that condition.
Focused command: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_lifecycle.py
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'staged_brake or
parses_autopilot_time or exposes_braking_health'` — 57 passed, 25 deselected.
The authorized future SITL command and estimated runtime remain as above; the
command cannot yet be executed successfully. No SITL, network sockets, or
commit were used.


## 2026-11-27 C1 completion

STATUS: DONE. C1 resolves the earlier guarded-return objection for this
single-aircraft measurement: the tool uses the existing guarded return and
LAND from its transit altitude, with confirmation of landing and disarm. No
recovery code or flight-pin gate was changed. The temporary unconditional
CLI refusal was removed. Flight pins still require an authorized clean revision
and running pinned simulator binaries; the organizer will prepare these.

The socket-free lifecycle tests exercise preflight with faked external pins,
camera and backend, the cooperative climb abort, five horizontal trials,
recovery/disarm confirmation and the D5 file with exact raw hash, 1.5 m
ASSUMED_CONFIG uncertainty and PROVISIONAL label. Separate lifecycle cases
cover stale position during climb and a leg: no further measurement holds or
trials, INVALID evidence, and no stop budget. A CLI test passes explicit SITL
arguments through the actual configuration and pin-validation entry point to
a fake lifecycle. The real backend speed configuration and unforced takeoff
path is also tested using a fake interface. These tests are synthetic, not
flight or SITL evidence.

Exact command after the organizer commits this work and creates matching pins
for the running one-UAV simulator (not executed here):

```
python3 scripts/staged_brake_latency_test.py --config config/brake_latency_1uav.yaml --sim-mode sitl --flight-backend ardupilot --uavsim-manifest /tmp/uavsim/rescue/manifest.json --flight-pins /tmp/uavsim/rescue/brake_flight_pins.json --log-dir /tmp/uavsim/rescue/brake_measurement --vehicles 1 --trials 4
```

Expected runtime is an unverified estimate of 5–15 minutes wall time at
sustained RTF >= 0.5, plus any preflight or recovery delays. The five drift
windows alone require at least 50 simulated seconds. The output directory
must not already contain a measurement artifact. No SITL, network sockets,
or commit were used.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_lifecycle.py
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'staged_brake or
parses_autopilot_time or exposes_braking_health'` — 58 passed, 25 deselected.
`git diff --check` passed.

## 2026-11-27 orchestrator review fix R1

STATUS: DONE. Removed `_defer_climb_health_fault` and its call from the base
orchestrator and removed the measurement subclass override. `git diff --
src/uavx/swarm_orchestrator.py` is empty: the climb path matches HEAD. Also
removed the measurement-specific GPS failsafe deferral in the hop path, so the
existing supervisor retains its normal dispatch and recovery decisions.
Measurement degradation stops further trials and records invalid evidence;
normal supervisor interruption and recovery are not deferred. The measurement
climb wrapper no longer turns a safety-interrupted hold into CLIMBED when a
stop has been requested.

Socket-free lifecycle tests now inject stale position and GPS degradation
during climb. The stale case records CLIMB_TELEMETRY_STALE, requests a safety
stop, records INTERRUPTED_NO_COMMAND, writes INVALID and sends no blind hold.
The GPS case records CLIMB_GPS_DEGRADED and exercises the existing
INTERRUPTED_HELD path. Both confirm individual landed/disarmed status after the
fake telemetry recovers; existing accounting reports DISARMED_ATTENTION_REQUIRED
and the measurement exits nonzero. No recovery accounting was changed.

Focused verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_lifecycle.py
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py
src/uavx/tests/test_phase2f_1c_b_climb.py -k 'staged_brake or
parses_autopilot_time or exposes_braking_health or
deadline_during_simultaneous_climbs or stop_signal_during_simultaneous_climbs'`
— 57 passed, 53 deselected. `git diff --check` passed.

A broader selection also ran
`test_critical_battery_without_gps_gets_the_existing_forced_landing_not_a_hold`:
57 passed, 1 failed, 52 deselected. This is the previously documented baseline
failure: the test expects CONFIRMED_LANDED_DISARMED while unchanged recovery
accounting returns DISARMED_ATTENTION_REQUIRED after the safety stop. Its
forced-landing and no-hold assertions pass. No SITL, sockets or commit were used.
The C1 command and runtime estimate above remain applicable.

## Fix 1

PROVISIONAL — pending organizer written confirmation.

STATUS: DONE for the measurement-tool backlog fix. The session is created
before takeoff; after the climb-abort observation and re-climb, the first
arrival wait previously read the oldest unconsumed position sample. A healthy
current telemetry snapshot did not make that queued sample fresh, so its
existing current-time health check correctly aborted the mission.

The climb collector, horizontal trial starts, and target-arrival waits now
resynchronize to the newest observation and require that observation to pass
both existing sample health checks. `resync_discarded_samples` records the
number of skipped sequence numbers (including samples already evicted from
the bounded history), attributed to the relevant climb or horizontal trial in
valid and invalid evidence. Sampling remains continuous through each stop
and drift window; ordinary reads still reject sequence gaps and stale samples.
Guarded/aborted recovery uses the existing recovery path, not this sample
queue. Trial starts and results are logged at INFO on the console. No safety
limits or recovery behavior were changed.

Socket-free tests cover a stale backlog with a fresh newest sample, a stale
newest sample resulting in INVALID, and an in-trial gap resulting in INVALID.
Focused verification:

- `timeout 300 python3 -m pytest -q src/uavx/tests/test_staged_brake_lifecycle.py src/uavx/tests/test_staged_brake_latency_summary.py src/uavx/tests/test_phase2c_guarded_rts.py -k 'not arm_wait_scales_with_measured_real_time_factor_and_climb_is_bounded_in_sim_time and not arm_wait_is_never_shorter_than_legacy_value and not backend_records_rts_outcome_and_reports_failure_honestly'` — 77 passed, 3 deselected (73 existing and 4 new cases).
- `timeout 300 python3 -m pytest -q src/uavx/tests/test_phase2f_1c_b_climb.py -k 'deadline_during_simultaneous_climbs or stop_signal_during_simultaneous_climbs or missing_telemetry_is_never_a_pass or interrupt_is_idempotent_no_duplicate_commands'` — 8 passed, 26 deselected.

The three excluded, unrelated backend tests stalled when run without their
command worker; the broader attempts were interrupted. The focused runs above
cover 81 existing cases and four new cases. No SITL, sockets, or commit were
used. The fix is synthetic-test evidence only; the organizer's flight
validation and written confirmation remain open.

## Fix 2

PROVISIONAL — pending organizer written confirmation.

STATUS: DONE. Raw trial and climb-abort evidence is written and SHA-256 hashed
before summary validation; a summary exception records `summary_error` in
`invalid_trials.json` and retains the CLI's exit 5. Incomplete collected
observations also retain hashed raw evidence. No stop budget is written when
summary validation fails.

A trial whose response travel covers its observed stopping distance is marked
`covered_by_latency`; its measured mean deceleration still participates in
`a_min`. Defined equivalent decelerations also participate. The budget records
per-trial predicted and observed distances and requires every horizontal
trial, including the aborted return, to pass with the combined worst response
latency, telemetry age and processing delay. The climb-abort trace ends at
first response, before a stop is observed, so it contributes to the timing
maxima but its stopping-distance comparison is explicitly unavailable. The
summary also reports maximum observed stopping distance, simulated time to
stop and hold drift. Position uncertainty remains ASSUMED_CONFIG; no nominal
WP_ACC or relaxed freshness is used.

Focused socket-free verification: `timeout 300 python3 -m pytest -q
src/uavx/tests/test_staged_brake_lifecycle.py
src/uavx/tests/test_staged_brake_latency_summary.py
src/uavx/tests/test_phase2c_guarded_rts.py -k 'not
arm_wait_scales_with_measured_real_time_factor_and_climb_is_bounded_in_sim_time
and not arm_wait_is_never_shorter_than_legacy_value and not
backend_records_rts_outcome_and_reports_failure_honestly'` — 78 passed,
3 deselected. The exclusions are the previously documented tests that stall
without their command worker. The check-failure test injects an incorrect
estimator result to exercise the independent guard; the prescribed estimator
otherwise mathematically covers each trial when the global timing maxima are
used. No SITL, sockets or commit. Organizer written confirmation and flight
validation remain open.
