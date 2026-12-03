# Result: incomplete offline diagnostic

OFFLINE lightweight-sim, NOT runtime acceptance. No production files changed.
The prototype runs the real orchestrator and L-chain executor using a synthetic
backend, with 1 s logs, a self-contained HTML map and an independent sampled
summary. The mock backend does not preserve all backend safety behavior; see
[BLOCKER.md](BLOCKER.md). The required 14 launches and rotation/replacement
cycle were **not achieved**. RUN20 against c29c38d was not attempted.

Command:

```
python3 -m tools.lightweight_sim run --num-uavs 14 --speedup 20 --out /tmp/lightsim_run6 --max-sim-s 4800
python3 -m pytest -q tools/lightweight_sim/tests
```

Run 6: 8/14 observed airborne; never launched indices 8–13. Termination
`CHAIN_LAUNCH_FAILED`; no rotation observed. No POIs supplied or reported.
Sampled airborne 3D minimum 30.00 m (vehicles 5 and 6 at 299 s); max altitude
25.26 m; no sampled geofence violations. Final sampled positions put all 14
unarmed on their own pads, but mock recovery is not faithful. Minimum battery
14.25%; vehicle 6 triggered `BATTERY_RTH_REQUESTED` at 1218.5 s during
recovery. Simulated time 1288.2 s in 13.0 s wall (about 99x on this machine).
The output files are `/tmp/lightsim_run6/log.json`,
`/tmp/lightsim_run6/summary.json`, and `/tmp/lightsim_run6/report.html`.

Minimum sampled deadline margins in seconds for indices 0–13: -15.1, -29.3,
-56.6, -102.9, -151.0, -192.4, -294.7, +332.0, unavailable, unavailable,
unavailable, unavailable, unavailable, unavailable. Negative means the
sampled aircraft passed the calculated latest time to begin its estimated
recovery; it is not evidence of an actual endurance violation. The mock run's
serial recovery coincides with worsening margins, but a production cascade is
not established. Multiple leg waits exceeded 60 s, including vehicle 5 behind
6 for 240 s. Example `/tmp/lightsim_run6/l_chain_events.jsonl`: `leg_refused`
at 734.2 s for vehicle 5, `reason: clearance timeout`; the timeout is raised
by `src/uavx/flight/chain_executor.py`'s clearance guard (near line 199).
The supervisor reported `BATTERY_RTH_REQUESTED` for vehicle 6 at 1218.5 s in
`/tmp/lightsim_run6/flight_summary.json`; mock LAND modes also caused
`FAILSAFE_OPERATOR_TAKEOVER` events. The latter reflects an unresolved backend
fidelity issue and must not be interpreted as a production flight finding.

Two focused simulator tests passed. Full production safety parity, meaningful
POI validation, time-scale fidelity and successful rotation remain open.
