# Step 2H-6: Report-Network Connectivity Monitoring and Relay Recovery

| | |
|---|---|
| Date | 2026-11-22 |
| Branch | `dev/2h-relay` |
| Status | **IMPLEMENTED / UNTESTED.** Only `py_compile` was run |

> **Update 2026-11-24 (Phase 1.1):** the status above is historical. The offline tests have since been run. One failed; commit `34f0560` fixed the cause (a brief revocable suspension counted as a relay failure) and repaired the test. 24 of 24 pass. Nothing has been flown, and `relay_replacement` stays `none` for the first flights.

## 1. What existed, and the gap

**Already in place:**
- `ReportLink`: multi-hop routing at the 100 m range, store-and-carry, resends, GCS deduplication. **Reports survive temporary disconnection.**
- Step 2H-1b: relay stations, with a degraded relay recorded at the end of a wave.
- Fleet safety: per-vehicle isolation and guidance withdrawal. This is the authority on vehicle failure.

**Missing:**
- no live view of the report network during a wave;
- no distinction between a telemetry blip and a lost relay;
- no way to restore a lost relay station other than store-and-carry.

**Scope note:** the 100 m range applies to the **target-report** network. UAVSim's MAVLink control link works at any distance, so a disconnected vehicle is a reporting-latency problem, never a flight-safety one. Nothing here ever commands a vehicle to protect connectivity at the expense of flight safety.

## 2. Built

| Part | File | Behaviour |
|---|---|---|
| `ConnectivityMonitor` | `src/uavx/connectivity_monitor.py` (new, pure) | Per vehicle: CONNECTED or DISCONNECTED (a multi-hop route to the GCS within range, over fresh, active vehicles only), TELEMETRY_STALE (age > 5 s, the gate's `LINK_FRESH_WALL_S`; transient), TELEMETRY_LOST (age ≥ 15 s; confirmed), INACTIVE (guidance withdrawn). Relays: ON_STATION, OFF_STATION (> 10 m from the station) or FAILED (INACTIVE or LOST). **A transient never changes a relay's verdict.** Events only on change. Connected and disconnected time, and the longest disconnection |
| Relay recovery decision | same | Policy `relay_replacement`, **default `none`**. With `nearest_searcher`: for a FAILED relay, the nearest **fresh, active** searcher, **once per station**, never leaving fewer than `min_searchers` (1) searching. **No launch:** it uses vehicles already airborne |
| Orchestrator integration | `src/uavx/swarm_orchestrator.py` | A passive monitor task during SEARCH (safety-tick period; ages from `drone.rx_age_s("position")`, the command gate's source). A reassignment ends that searcher's sweep through the normal `fly_to` path (`REASSIGNED`); it then flies to the failed relay's station **at its own layer**, through the command gate, and holds while any other vehicle searches. Records `search.connectivity` and `search.relay_reassignments`. A monitor crash is logged and never affects the flight |
| Config | `flight_backend.connectivity` (`config.py`) | Validated at CHECK; invalid settings reject the plan before movement. `range_m` always comes from `comms.max_range_m` (100 m) |

**Hand-off to the campaign:**
- A reassigned strip ends the wave as SEARCH_PARTIAL, and its lanes are not credited.
- So the next wave's staleness ordering (2H-5) puts them first.
- An isolated relay is retired from the campaign by the existing outcome rule (2H-4).

## 3. Static review findings (fixed)

1. **Clock mixing:** my first version derived TELEMETRY_LOST from a simulated-time tick minus a wall-clock age. It now uses the telemetry age only.
2. **Deadlock avoided by design:** the original relays hold until `searchers_done`, which is set after the searcher gather. A reassigned searcher is *inside* that gather, so it holds on a separate `searching` set, maintained with `try/finally`.
3. **Freshness source:** the state's construction-time stamp would make every vehicle look stale in some backends. The monitor now uses `rx_age_s` like the command gate, with the stamp only for simple stand-ins.
4. **Test design:** forging telemetry ages would also block the gate's recovery commands. The mocked test withdraws the relay's guidance instead (the existing per-vehicle mechanism).

## 4. Risks

| Risk | Detail |
|---|---|
| Live freshness | That `rx_age_s("position")` stays fresh during normal flight is INFERRED from the gate's use of it, not measured in a monitor run |
| Mocked-test timing | The recovery test depends on the monitor ticking before the searchers finish their strips (likely, given the 0.05 s ticks against 0.2 s leg waits; not guaranteed) |
| Recovery choice | A reassigned searcher abandons its strip mid-way. That is the policy's trade-off (continuous reports against coverage), which is why it is opt-in |
| Not handled | A relay drifting OFF_STATION is reported but not corrected (a re-command to the station is PLANNED); a disconnected searcher is not steered back toward coverage |
