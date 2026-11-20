# First Single-UAV Autonomous Flight: Readiness (Phase 2F-1s, Runbook Revision 11)

| | |
|---|---|
| Date | 2026-11-20 |
| Scope | Smallest safe single-UAV variant of the approved 2F-1c flight procedure. Prepared and tested offline; **not flown**. No simulator session, no Azure change |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN. Offline/mocked tests are not flight evidence |

## Verdict

**Ready for the user's flight authorization.** Nothing will run until the user gives the exact authorization in §7. Everything is reused: §6b telemetry init, §7 identity and disarmed checks, the command audit and allow-lists, evidence and freshness checks, both cleanup gates, the existing mission controller, and the §6c RTF rule.

## 1. Single-UAV support (VERIFIED)

- **Officially supported:** the organizers' own `uavsim/scenarios/forest_rescue_headless.yaml` uses `fleet: count: 1`. Our staged `official_1uav.yaml` (sha `198d1dee…`) differs from the approved 2-UAV scenario **only** in that count. It is the file the 2-UAV scenario was derived from.
- **Not modified:** no organizer-owned asset was changed.
- **Single vehicle in the simulator:** with the 1-UAV scenario only `ardupilot_iris_gimbal_0` (sysid 1) exists, so there is no second vehicle to park.

## 2. Mission controller (minimal change)

**Blocker found:** the safety-hardened fleet path in `swarm_orchestrator.py` was enabled only for **more than one** vehicle. That path holds the per-vehicle preflight, short-hop mission, deadline, climb monitor, command gate, staggered recovery, recovery supervisor, strict confirmation, liveness record and exit codes. A single vehicle fell back to the older single-UAV path, which has none of the 2F-1c0 to E safeguards.

**Fix:** 2 lines.
- An **explicit** fleet selection (`uavsim_vehicles: "1"`) now uses the hardened path for a fleet of one.
- `_fleet_diagnostics` keys on the fleet path, so `safety_timeline` exists for the cleanup gate.
- With no selection, the legacy behaviour is unchanged (existing test still passes).

**Mission:** `config/uavsim_1uav_short_hop.yaml`, the approved 2-UAV config with **only** the vehicle selection and name changed (a test asserts exactly 2 differing lines):
1. Preflight, with every vehicle disarmed and ON_GROUND (§7 and the controller preflight: identity, battery ≥ 60 %, pad in geofence, own pad as recovery destination).
2. Arm and take off through the existing audited path (speed limit verified first; pre-arm checks never forced) to the approved **20 m** base layer (ceiling 40 m).
3. Hold 10 s simulated.
4. **One 40 m east waypoint** to (−316, −15), inside the open-ground zone.
5. Dwell 20 s simulated.
6. Guarded return to its own pad, then landing.
7. **Strict confirmation:** disarmed, altitude ≤ 0.5 m, fresh heartbeat and position. Exit 0 only then.
8. Telemetry, liveness record, command ledger and safety timeline preserved; then §12 evidence and the §13 gate.

Throughout: deadline T0+720 s (checked every 0.5 s, including the climb), geofence, battery and failsafe supervision, command gate, and recovery supervisor (120 s stall). All are existing values.

## 3. Tooling made fleet-size aware (`NV` = 1 or 2)

- **Where `NV` comes from:** it is set before §1 and written into `env.sh` (default 2).
- **Probe:** strict identity prefix (gimbal_0/sysid 1, then gimbal_1/sysid 2). Anything else is `BLOCKED_UNEXPECTED_FLEET`. `state` TRUE requires every vehicle TRUE. `route --fleet`. The manual-LAND `gate` needs 2 vehicles (manual LAND stays prohibited).
- **Cleanup gate:** the vehicle count comes from the run manifest and must equal the probe's report.
- **`send_verified`:** checks the manifest's vehicles and the target's membership.
- **§6b:** loops over `NV` vehicles and **refuses if `NV` is not 1 or 2**.
- **§7:** requires exactly `NV` vehicles.
- **§2, §5, §9, §12:** select the `NV` scenario, config and layers.
- **§1:** keeps a pre-set `RUN_ID`, so it can be authorized in advance.

**Defects found by the new tests and fixed before any flight:**
1. §7 endpoint uniqueness was hard-coded `== 2`, which would have stopped a real single-UAV run at §7.
2. §6b passed with **zero** requests if `NV` was unset (fail-open). It now refuses.
3. A bash quoting bug in `send_verified`.

## 4. RTF gate integration

- **Monitor:** `scripts/rtf_monitor.py` is unchanged; §6c applies as written.
  - Before arming: fresh RTF data and a 15-s average ≥ 0.50, otherwise **do not arm**.
  - In flight: rolling < 0.50 for 15 s means `PERFORMANCE_GATE FAIL`. Then start nothing further, send no vehicle command, report and wait.
- **Expectation (REPORTED, Phase 2E F1/F1r):** one UAV ran 0.52–0.54 on the ground and 0.84–0.87 airborne. The pre-arm check is **marginal** (about 0.02 above the limit). If it fails, the procedure stops before arming, by design.

## 5. Tests

| Suite | Result |
|---|---|
| `src/uavx/tests/test_phase2f_1s_single_uav.py` (real orchestrator, fake vehicle) | **13 passed**. Covers: config differs only in selection and name; hardened path for a fleet of one; legacy path unchanged; **complete mission** (takeoff 20 m → one waypoint (−316, −15, 20) → return → LANDED, `CONFIRMED_LANDED_DISARMED`, supervisor COMPLETED); second manifest vehicle never connected or commanded; ledger only for vehicle 1, with no LAND, arm or mode commands; deadline before takeoff (never arms); deadline in HOLD, LEG and DWELL (no new waypoint, recovered); leg timeout (hold, recovered); hung recovery never a success; liveness record for one vehicle |
| `tests/test_phase2f_1s_tools.py` | **25 passed**. Probe identity and refusals; manual-LAND gate needs 2; single-vehicle state TRUE, and UNKNOWN without 245 (loopback); `route --fleet`; §7 × `NV` (5 cases); `send_verified` single vehicle and a non-manifest vehicle; gate vehicle count; **real gate plus real probe PERMIT** for a landed single vehicle (loopback); §6b single vehicle (one request); §6b refuses with `NV` unset; `env.sh` `NV` and scenario; assets |
| Existing Phase 2F runbook tests (gates, probe/manifest, `EXTENDED_SYS_STATE`, revision 10) | Pass (fixtures now use the real manifest; `NV` passed explicitly) |
| **Full offline suite (main VM)** | **1245 passed, 1 xfailed**, rc 0 (runbook §0 updated) |
| **Worker suite** (`src/uavx/tests`, after sync) | **1069 passed, 5 skipped, 1 xfailed**, rc 0. Skips: official checkout and evidence files exist only on the main VM |
| Shell syntax | 30 of 30 runbook bash blocks; embedded helpers and gate; probe parses |

Embedded tools (revision 11):
- `vehicle_probe.py` `987d7e87…`;
- `cleanup_gate.sh` `1f510121…`;
- `helpers.sh` `bef522e7…`.

## 6. Worker synchronization (runbook §3)

- **Result:** dry run 0 deletions; 3 files sent (`swarm_orchestrator.py`, the new controller test, `uavsim_1uav_short_hop.yaml`). The 12 runbook files are identical, and **all 169 files** under `src`, `scripts` and `config` pass `sha256sum -c` on `pushpak-spot`.
- **Untouched:** the official organizer repository and image.
- **Evidence:** `phase_reports/phase_2F/evidence/worker_sync_2F1s/`.

## 7. Flight authorization required (template; not an authorization)

Template file: `phase_reports/phase_2F/FLIGHT_AUTHORIZATION_TEMPLATE_2F1s.md`. Planned `RUN_ID`: **`2F1s_FIRST_FLIGHT_01`**.

Exact text required from the user:

> I authorize ONE single-UAV autonomous simulator flight, run 2F1s_FIRST_FLIGHT_01, on the Azure worker pushpak-spot, using the official UAVSim 1-UAV scenario and vehicle ardupilot_iris_gimbal_0 (sysid 1) only. Procedure: Phase 2F runbook revision 11 with NV=1, including the §6b EXTENDED_SYS_STATE telemetry request. Mission: config/uavsim_1uav_short_hop.yaml (arm, take off to 20 m, hold, one 40 m east waypoint, return to its own pad, land, confirm disarmed and on ground). Conditions: all existing gates, limits and timeouts apply; the §6c RTF rule applies (do not arm if the 15-s RTF is below 0.50; if RTF stays below 0.50 for 15 s in flight, start nothing further, send no vehicle command, and report); no manual LAND or other manual flight command; cleanup only through the documented gates. A blocked-run teardown (§11 J5) needs my separate authorization.

## 8. Remaining risks (not blockers to authorization)

1. **Mock-only flight logic.** Takeoff, climb monitoring, the waypoint, guarded return, landing, the recovery supervisor and SIGINT recovery have run live only against fakes. This flight is their first live exercise. (Earlier REPORTED live single-UAV flights used the older path.)
2. **Marginal ground RTF** for 1 UAV (0.52–0.54 against 0.50).
3. **Live `/stats` format** is untested. The monitor fails safe: no samples means no pre-arm PASS.
4. **Not live-validated:** the guarded return-to-spawn on this path; in-flight `PERFORMANCE_GATE` handling.
5. **Known limits:** D-B1 (no protection after an abrupt mission death), D-B3, the official `uavsim down` SIGKILLs MAVProxy internally, and §15.2 clock agreement needs 2 vehicles (scaling criterion only).
