# Phase 2F-1a: Multi-Vehicle Simulator-to-Mission Integration (up to 6 UAVs)

**Date:** 2026-11-09, about 18:17–18:40 UTC.
**Branch:** `run-env`, HEAD `5378402`. Nothing committed or pushed.
**Scope:** mocked tests only. **No live flights and no simulator runs.**
- Companion-loss failsafe not enabled.
- No physics, world or flight-parameter change.
- 2F-1b and 2F-1c not started.

**Tags:**
- VERIFIED: checked here by a mocked test or code reading.
- MOCKED: behaviour shown only with stand-ins, not with real ArduPilot.
- PLANNED, BLOCKED, UNKNOWN: as before.

## 1. Result

| Item | Status |
|---|---|
| Up to 6 manifest vehicles bound to the mission fleet (unique name, sysid, endpoint, own spawn as home) | VERIFIED (mocked) |
| Every vehicle connected and its sysid verified before any takeoff; otherwise nothing takes off | VERIFIED (mocked) |
| Commands and telemetry isolated per vehicle (real interface classes, simulated cross-talk) | VERIFIED (mocked) |
| One vehicle failing (connect, takeoff, in flight) is isolated; the others are neither stopped nor redirected | VERIFIED (mocked) |
| Single-UAV behaviour preserved | VERIFIED: all 605 earlier tests pass unchanged |
| Any of the above with real ArduPilot SITL, MAVProxy and UAVSim | **NOT VERIFIED.** PLANNED for 2F-1c |

Tests: **59 new (25 test functions, parametrised over 2/4/6 UAVs). Full suite 660 passed, 1 xfailed** (pre-existing legacy MAVSDK bug).
- Before Phase 2F: 601 passed.
- After step 0: 605 passed.

Evidence: `evidence/step_2F_1a/`
- `pytest_full_after_2F_1a.txt`
- `pytest_phase2f_verbose.txt`
- `phase2f_changes_since_backup.patch`
- `SHA256SUMS_after_2F_1a`

## 2. Changed files

| File | Change | Lines changed vs backup |
|---|---|---|
| `src/uavx/flight/uavsim_binding.py` | New: `MAX_FLEET_VEHICLES = 6`, `parse_vehicle_selection`, `select_uavsim_vehicles`, `validate_fleet_identity`. `apply_uavsim_manifest_to_config` accepts one vehicle or a list; the geofence covers every spawn | 100 |
| `src/uavx/swarm_orchestrator.py` | Constructor gains `uavsim_vehicles`, plus fleet bookkeeping (`fleet_connection_report`, `fleet_connection_verified`, `vehicle_outcomes`). `_initialize_ardupilot_backend` rewritten as the fleet connection check. New `_isolate_vehicle` and `_active_vehicle_ids`. Takeoff gate and per-vehicle takeoff isolation. `_failsafe_tick` split into a fleet loop and `_failsafe_tick_vehicle`, whose body is unchanged, only dedented. Fleet mission clock for N > 1 | 280 (mostly the dedent) |
| `src/uavx/timebase.py` | New `FleetSimSource` class, appended; `Dict` import | 36 |
| `src/uavx/config.py` | `FlightBackendConfig.uavsim_vehicles`, `min_connected_vehicles`, and YAML parsing for both | 7 |
| `scripts/run_swarm_mission.py` | `--uavsim-vehicles` (count or comma list, at most 6) | 4 |
| `src/uavx/flight/ardupilot_interface.py` | Step 0 (already reported): strict sysid and component binding, foreign-telemetry drop | 32 |
| `src/uavx/tests/test_phase2f_multi_uav.py` | New test file | new |

Not changed:
- world files, scenarios and official `.parm` files;
- `config/uavsim_link_failsafe_overlay.parm` (still off);
- `companion_heartbeat_sysid` defaults;
- physics.

## 3. Architecture changes

### 3.1 Vehicle selection

The selection comes from `--uavsim-vehicles` or `flight_backend.uavsim_vehicles`:
- `"4"` means the 4 lowest manifest indices;
- `"ardupilot_iris_gimbal_3,ardupilot_iris_gimbal_1"` or `"4,2"` selects by name or sysid, in that order;
- leaving it unset keeps the earlier single-UAV mode (`--uavsim-vehicle`), unchanged.

Selection rejects all of the following before anything connects:
- more than 6 vehicles, or 0;
- a count larger than the manifest;
- unknown or repeated selectors;
- any duplicate name, sysid or MAVLink endpoint port;
- an invalid sysid (outside 1–255), a missing endpoint or a non-finite spawn.

### 3.2 Fleet connection check (`_initialize_ardupilot_backend`)

1. One `AsyncArduPilotBackend` per vehicle: its own endpoint, its own sysid and its own failsafe supervisor.
2. All vehicles connect concurrently with `gather(return_exceptions=True)`, so one vehicle's error or timeout cannot cancel another's connection.
3. A vehicle passes only if `connect()` returned `True` **and** the bound target sysid equals its manifest sysid. This adds a third check on top of the interface (step 0) and backend checks.
4. **Default policy: all selected vehicles must pass.** Otherwise every link is closed, the result is `FLIGHT_BACKEND_CONNECT_FAILED`, and nothing takes off.
5. Optional `flight_backend.min_connected_vehicles: k`, for N > 1 only. If at least *k* vehicles pass, the failed ones are isolated (link closed, added to `failed_nodes`, never commanded) and the rest continue. Below *k* it fails closed.
6. The result is recorded per vehicle in `fleet_connection_report` (`OK` or `FAILED: …`). `fleet_connection_verified` is set only when the check passes.

### 3.3 Takeoff gate (`takeoff_fleet`)

- On the ArduPilot SITL path, takeoff is refused with `FLEET_NOT_VERIFIED`, and **no** takeoff command is sent, unless the fleet check passed.
- Isolated or unconnected vehicles get neither a command nor the legacy simulated "airborne" telemetry.
- With N > 1 and **some** takeoffs failed, each failed vehicle is told to land (it is over its own pad) and isolated, and the others continue.
- If all takeoffs fail, or with a single UAV, the result is `TAKEOFF_FAILED` as before.

### 3.4 Isolation in flight (`_failsafe_tick`)

- A single UAV behaves as before: its terminal failsafe event ends the mission.
- With N > 1, a terminal event retires **only that vehicle**. Terminal events include:
  - telemetry lost on a guarded return;
  - forced landing or a landing on open ground;
  - operator takeover or native RTL;
  - return completed.

  A retired vehicle is never evaluated or commanded again and leaves planning and reporting through `failed_nodes`. The mission ends when no active vehicle remains.
- Other vehicles' backends, sysids and targets are untouched (tested).

### 3.5 Mission clock with N > 1 (`FleetSimSource`)

Before this change the clock followed vehicle 0 only. A lost or isolated vehicle 0 would then have stalled the clock for the whole fleet, and stall aborts would end the mission. The fleet source works as follows:
- It advances by the largest per-vehicle increase since that vehicle's previous sample.
- Under lockstep the fleet advances once per step, not N times.
- A silent, isolated or rebooted vehicle neither stops nor rewinds the clock.
- Per-vehicle boot offsets never cause a jump.

The single-UAV clock is unchanged.

## 4. Failure scenarios tested (mocked)

| Scenario | 2 | 4 | 6 | Expected and verified behaviour |
|---|---|---|---|---|
| All vehicles connect | ✓ | ✓ | ✓ | All verified, each backend on its own vehicle, sysid and endpoint |
| Missing heartbeat (connect returns False) | ✓ | ✓ | ✓ | Default: nothing takes off, every link closed, report names the vehicle |
| Wrong sysid bound | ✓ | ✓ | ✓ | `SYSID_MISMATCH expected …`, fails closed |
| Connection timeout (`asyncio.TimeoutError`) | ✓ | ✓ | ✓ | Fails closed, the other vehicles still recorded `OK` |
| Connection error (exception) | ✓ | ✓ | ✓ | Same |
| Duplicate sysid, endpoint or name in manifest | (4) | | | Rejected before any connection object exists |
| Invalid sysid, >6 vehicles, count > manifest, repeated or unknown selector | ✓ | | | Rejected at selection |
| Partial fleet allowed (`min_connected = N−1`) | ✓ | ✓ | ✓ | Failed vehicle closed and isolated; others take off; no fake airborne state |
| Partial fleet below the minimum (3 of 6 failed, minimum 4) | | | ✓ | Fails closed |
| Takeoff before the fleet check | ✓ | ✓ | ✓ | `FLEET_NOT_VERIFIED`, zero takeoff commands |
| One takeoff fails | | ✓ | ✓ | That vehicle lands and is isolated; others continue |
| All takeoffs fail | ✓ | | | `TAKEOFF_FAILED`, as before |
| Vehicle 0 lost in flight | ✓ | ✓ | ✓ | Only it is isolated, never re-evaluated; the mission ends only after the last vehicle |
| Vehicle disconnect or operator takeover mid-mission | | ✓ | | Other vehicles' sysids and targets unchanged |
| Vehicle 0 silent, then isolated: mission clock | ✓ | ✓ | ✓ | Clock keeps advancing, no stall, no jump |
| Cross-talk: every link hears every vehicle plus a GCS heartbeat, shuffled | ✓ | ✓ | ✓ | Each **real** `ArduPilotFlightInterface` binds its own sysid; each poll keeps only its own telemetry |
| Real `AsyncArduPilotBackend` construction | ✓ | ✓ | ✓ | Own sysid, own target, distinct endpoints |
| Single-UAV mode | 1 | | | Binding, init and failsafe termination unchanged |

**Check that the tests can fail:** each safeguard was disabled in turn and the code then restored, byte-identical, checked with `cmp`.
- Takeoff gate disabled: 3 tests failed.
- Per-vehicle isolation disabled: 4 tests failed.
- Fleet clock disabled: 3 tests failed.

## 5. Mocked versus verified

| Capability | Mocked tests | Real simulator |
|---|---|---|
| Multi-vehicle binding from the manifest | VERIFIED (synthetic manifest in the documented schema; field names match the live F2 manifest) | NOT RUN |
| Unique sysid per vehicle, enforced | VERIFIED | NOT RUN |
| All vehicles connected before takeoff | VERIFIED (fake backends) | NOT RUN |
| Command and telemetry isolation | VERIFIED with the real interface classes and fake pymavlink connections | NOT RUN: real MAVProxy routing per endpoint is PLAUSIBLE, not tested |
| Isolation of a failed vehicle | VERIFIED (failsafe outcomes injected) | NOT RUN |
| Mission clock across vehicles | VERIFIED (synthetic `sim_time_s`) | NOT RUN. A live 2-UAV clock check exists from Phase 2E (REPORTED) |

**No live multi-UAV capability is claimed.**

## 6. Remaining blockers and known gaps (for 2F-1b and 2F-1c)

1. **Cruise altitudes are not separated per vehicle yet.** `_get_cruise_altitude` uses an old table keyed `UAV_1…UAV_8`, so every manifest vehicle (`ardupilot_iris_gimbal_*`) gets 20 m. **A live multi-UAV takeoff must not happen before 2F-1b adds per-vehicle altitude layers and staggered landing.** BLOCKER for 2F-1c.
2. Only one camera receiver and bridge (one port). Per-vehicle bridges are PLANNED in 2F-1b.
3. Mission logic beyond connect, takeoff and failsafe (planner tasks, waypoint guidance, end-of-mission recovery for N vehicles on the ArduPilot path) has not been exercised with N > 1, even mocked. UNKNOWN; covered by 2F-1b mocked mission tests.
4. A vehicle isolated mid-flight after **operator takeover or native RTL** is no longer commanded by us: by design, the autopilot or operator owns it. A vehicle isolated after **telemetry loss** relies on ArduPilot's own behaviour, because the companion overlay is off. This needs a live per-vehicle failsafe review (2F-1d) before the overlay is considered.
5. `min_connected_vehicles` (partial fleet) is opt-in. The default requires every selected vehicle. Using partial fleets in a mission is a team decision.
6. The worker is a Spot VM; its container is exited and its source is out of date. Sync before 2F-1c.

## 7. Rollback

Backups (taken before 2F; checksums in `evidence/backup_before_2F/SHA256SUMS`):

```bash
cd ~/uavx-project; B=phase_reports/phase_2F/evidence/backup_before_2F
sha256sum -c $B/SHA256SUMS
for f in src/uavx/flight/ardupilot_interface.py src/uavx/flight/uavsim_binding.py src/uavx/timebase.py \
         src/uavx/swarm_orchestrator.py src/uavx/config.py scripts/run_swarm_mission.py; do cp -p $B/$f $f; done
rm src/uavx/tests/test_phase2f_multi_uav.py
PYTHONDONTWRITEBYTECODE=1 ~/uavx-env/bin/python -m pytest -p no:cacheprovider -q   # expect 601 passed, 1 xfailed
```

To roll back only 2F-1a and keep step 0's interface hardening, restore all files above except `ardupilot_interface.py`, and remove the tests after the line `# Phase 2F-1a:` in the test file.

**Note on `timebase.py`.** Its backup was made right after the edit, not before. The edit only appended `FleetSimSource` and changed one import line, so the original was rebuilt exactly by reversing those two changes. The other five files were backed up before editing.

The full diff is in `evidence/step_2F_1a/phase2f_changes_since_backup.patch`.

**Stopped after 2F-1a. Waiting for approval before 2F-1b.**
