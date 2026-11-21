# First Single-UAV Flight Attempt, Run 2F1s_FIRST_FLIGHT_01: Results

| | |
|---|---|
| Date | 2026-11-21 (T0 07:16:14Z) |
| Authorization | The user's verbatim flight authorization for ONE single-UAV flight, run `2F1s_FIRST_FLIGHT_01` (`evidence/live/2F1s_FIRST_FLIGHT_01/FLIGHT_AUTHORIZATION.txt`, sha `0bb515ab…`) |
| Procedure | Runbook revision 11, `NV=1`, worker `pushpak-spot`, commit `aa461cf` |
| Outcome | **STOPPED BEFORE ARMING by the §6c pre-arm RTF rule.** The mission was not started; the vehicle was never armed; no flight command was sent. Cleanup went through the NEVER-ARMED gate (PERMITTED) |

## Verdict

**FIRST FLIGHT: NOT FLOWN.** All procedure gates passed up to the pre-arm RTF check:
- the §0 suite;
- the assets and sync;
- the pre-start check;
- bring-up;
- affinity;
- §6b telemetry init;
- §7 identity and probe.

The pre-arm RTF check then failed. The simulator ran at **0.48× real time with one UAV on the ground**, below the user's 0.50 floor. Under the rule ("If RTF is already below 0.50× before takeoff, do not arm") the run stopped there and waits for the user's decision.

## Step results (VERIFIED, live)

| Step | Result |
|---|---|
| §0 suite at HEAD `aa461cf` | **1245 passed, 1 xfailed**, rc 0 |
| §0 step-E checksums | 9 of 10 OK. `swarm_orchestrator.py` differs **as expected**: the step-E sha is the file at `aa461cf~1`, and the only change since is the reviewed revision 11 two-line change (`00_stepE_sums_note.txt`, `00_stepE_sums_deviation.diff`) |
| §1 helpers | sha `bef522e7…` on both machines |
| §2 assets | All 5 OK, including `official_1uav.yaml` `198d1dee…` and the parm `82fca059…`. Probe `987d7e87…`, gate `1f510121…`, identical on the worker |
| §3 sync | 0 deletions, 0 files transferred; "worker source == main VM source" |
| §4.0 / §4 | `PRESTART_OK`. Container started; postCreate complete; 0 simulator processes |
| §5 | Scenario `count: 1`; `up rc=0` at T0+27 s; manifest with 1 vehicle |
| §6 | gz main thread on CPU 2; 25 other threads and arducopter on 3–7 |
| §6c | Monitor running; live `/stats` parsing **VERIFIED** for the first time (sim time and Gazebo RTF read correctly) |
| §6b | `SET_MESSAGE_INTERVAL 245` sent to sysid 1 only through `send_verified` (class `TELEMETRY_INIT`, authorized by `FLIGHT_AUTHORIZATION.txt`); `route --command 511` **PASS**; recorder stopped cleanly |
| §7 | `IDENTITY OK` (gimbal_0, sysid 1, 14650/14750). Probe exit 0, verdict **TRUE**: landed and disarmed, battery 100 %, position valid and within 2 m of the pad, `foreign {}` |
| **Pre-arm RTF (§6c rule 1)** | **FAIL**: 15-s average **0.480** (status 0.7 s old); gate latched FAIL at 07:17:27Z (`80_RTF_GATE_FAIL.json`). Mission not started (`81_prearm_rtf.txt`) |
| §13 NEVER-ARMED | Gate **PERMITTED**: no BLOCKED; no mission process; recorder stopped; 1 telemetry-init record consistent; mission never started; fresh independent probe TRUE. `uavsim down` rc 0; 0 simulator processes; container left idle |
| §14 | Copied back; worker source unchanged; tlog copied separately |

## RTF figures (1 UAV, on the ground, disarmed)

Over 135 s (07:16:54Z to 07:19:31Z, `80_rtf.csv`):

| Metric | Min | Mean | Max |
|---|---|---|---|
| Instantaneous RTF | 0.382 | 0.482 | 0.514 |
| 5-s rolling | 0.451 (final min) | 0.485 | 0.508 |
| 15-s average | 0.469 | 0.483 | 0.502 |
| Gazebo's own `real_time_factor` | 0.163 | 0.500 | 0.606 |
| CPU (host) | 25 % | 35 % | 46 % |
| GPU util | 0 % | 6 % | 10 % |

- RAM: about 3.3 GB used of 56 GB.
- Active UAVs: 1.
- Steady around 0.48, not a transient: the 15-s average exceeded 0.50 only once (0.502), in the first seconds.
- This is **below** the Phase 2E single-UAV ground figure (0.52–0.54, REPORTED), so the marginal case flagged in the readiness report occurred.

## Findings

1. **D-RTF-1 (runbook defect, minor, no safety effect).** §6c records only the PID of the `nohup bash -c` wrapper in `probes.pids`. The §13 cleanup `kill` therefore stopped the wrapper, but the `docker exec … gz topic` client and `rtf_monitor.py` kept running after cleanup. They are read-only and send nothing. They were stopped with one SIGTERM and logged. Fix: record the pipeline's process group or child PIDs.
2. **Cosmetic:** the cleanup gate's message says "both vehicles landed and disarmed" for a fleet of one. The check itself is manifest-based and correct.
3. **The deadline is unaffected:** no mission ran, so T0+720 s was never used.

## Decision needed from the user (no action taken)

The rule as written prevents this single-UAV flight on this worker today. Options, none of which have been carried out:
- **(a) Change the pre-takeoff floor.** Examples: apply 0.50 to airborne RTF only (1 UAV airborne measured 0.84, REPORTED), or set a lower ground floor such as 0.45. This is a rule change that only the user can make.
- **(b) Improve simulator performance** without changing the official assets. The Gazebo main thread is the bottleneck (Phase 2E).
- **(c) Use a larger or different worker.** This needs Azure approval; no Azure action was taken.

Any new attempt needs a **new RUN_ID and a new authorization**, because this authorization covered one run.
