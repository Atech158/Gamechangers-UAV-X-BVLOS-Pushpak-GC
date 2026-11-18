# 2F-1c runbook revision 4: validation report

**Date:** 2026-11-12.

**Scope:** local, non-destructive validation on the main VM only. What was not done:
- no simulator, UAVSim, Gazebo, MAVProxy or worker use;
- no SSH, Azure or container operation;
- no vehicle was involved, and nothing was committed.

**How to read the results:**
- "Synthetic loopback" tests send hand-built MAVLink packets to local test ports (39850/39851). They test the tools' logic, **not** a real link, stream rates or a vehicle.
- Every live-relevant item remains **UNVERIFIED**.

## Files

| Path | What |
|---|---|
| `tools/vehicle_probe.py` | Extracted from the runbook. sha `893764dd4d4e22c30eaa14adc632f304f1e7026133afe769a2b38af27c3aae92` |
| `tools/cleanup_gate.sh` | Extracted from the runbook. sha `5c772201b3836896306debfd9551dce5b1a21d69e3ed60b8b8fefd6c2cdc604b` |
| `tests/synthetic_probe_tests.py`, `tests/cleanup_gate_tests.sh`, `tests/s13_test.sh` | The test scripts (run from the scratch directory beside the tools) |
| `outputs/01`–`07` | Exact commands and results |

## Results

| # | Check | Command (exact) | Result | Label |
|---|---|---|---|---|
| 1 | Does a second pymavlink-style listener steal datagrams? | Inline Python, `outputs/01_udp_reuse_experiment.txt` | Two `SO_REUSEADDR` binds both succeed; the second receives **20/20** and the first 0. An exclusive bind refuses competitors in **both** orders (`Address already in use`) | VERIFIED (local) |
| 2 | Probe logic (findings A, C, D, E; acceptance analysis) | `~/uavx-env/bin/python -I synthetic_probe_tests.py` | **27 passed, 0 failed**, rc 0 (`outputs/02`) | VERIFIED (local) |
| 3 | Cleanup gate logic (finding B) | `bash cleanup_gate_tests.sh` | **26 passed, 0 failed**, rc 0: 3 permitted with complete evidence, 23 refused (`outputs/03`) | VERIFIED (local) |
| 4 | §13 blocks **exactly as extracted from the runbook**, with a stub `docker` first on PATH | `bash s13_test.sh` | **5 passed, 0 failed.** Refused gate: docker never invoked and no `13_cleanup_done.txt`. Permitted gate: cleanup ran against the stub (`outputs/04`) | VERIFIED (local) |
| 5 | Static syntax of every shell block | Extract the 21 ```` ```bash ```` blocks; `bash -n` on each | **21/21 OK** (`outputs/05`). No operational command was executed | VERIFIED (local) |
| 6 | Embedded tools are byte-identical to the tested ones | `sha256sum` of the tested files vs files extracted from the runbook's heredocs; `py_compile`; `bash -n` | Identical (`893764dd…`, `5c772201…`); compile and parse OK | VERIFIED (local) |
| 7 | Every log fragment the runbook relies on exists in the source | `grep -rnF -- "<fragment>" src/uavx scripts/run_swarm_mission.py \| grep -v /tests/` | **26/26 found**, 0 missing (`outputs/06`) | VERIFIED (code) |
| 8 | Production unchanged; backups intact; Git unchanged | `sha256sum -c` (pre-task list and the 2F-1c0 list); `sha256sum -c SHA256SUMS` in the rev1, rev2 and rev3 backup directories; `git rev-parse HEAD`; status diff for `src/`, `scripts/` and `config/` | All OK. HEAD `5378402e…`, branch `run-env`; `src`/`scripts`/`config` status identical to the snapshot (`outputs/07`) | VERIFIED (local) |
| 9 | Path and section consistency | `grep` for revision 3 artefacts, `§n` references vs headings, `$RUN/probes/*` writers vs readers | Revision 3 tool names appear only in the "replaces" sentence; every `§n` used has a heading; every file read is written earlier | VERIFIED (review) |
| 10 | SIGKILL never introduced | `grep -n "SIGKILL\|kill -9\|-KILL"` | Only prohibitions ("never SIGKILL") | VERIFIED (review) |
| 11 | No contradiction between runbook and notes | Manual review plus a scan for revision 3 instruction strings. The older notes sections now carry "superseded by revision 4" | One intentional hit: §7 "may still go ahead" (an untrusted probe only disables L1, which is BLOCKED anyway) | VERIFIED (review) |
| 12 | Cleanup cannot proceed on UNKNOWN | Items 3 and 4: probe UNKNOWN, probe exit 0 with a vehicle UNKNOWN, missing exit, missing summary, missing manifest, `BLOCKED` record, recorder alive, mission alive | Every one refused | VERIFIED (local) |
| 13 | Checked against `STEP_2F_1C0_SAFETY_REPORT.md` | Manual review of §9–§11 and §15–§16 | Consistent with report §2 and §5. Revision 4 adds the D1–D3 code findings, which the report did not cover | VERIFIED (review) |

## Not validated (by design or by scope)

- Any behaviour against a real or simulated vehicle:
  - stream availability (EXTENDED_SYS_STATE, SYS_STATUS);
  - real message rates;
  - the ENU conversion against the pads;
  - `send-keys` delivery;
  - tlog location.

  Appendix A of the runbook defines that test. It needs its own authorization.
- `ss` and `flock`-free port checks on the worker: `ss` is assumed present (iproute2). If it is missing, the procedure fails closed to BLOCKED.
- `shellcheck`: not installed on the main VM, so not run.

## Remaining BLOCKED and UNKNOWN (summary; full list in runbook §16 and the revision notes)

- **BLOCKED:**
  - manual LAND (no mission-side position source);
  - mid-climb cancellation;
  - stop without recovery start;
  - no recovery by T0+16:30;
  - silent recovery beyond 900 s;
  - crash with vehicles possibly airborne;
  - exit code 3;
  - link-lost vehicle at recovery;
  - a queued vehicle with low battery;
  - cleanup without a manifest;
  - SIGKILL, crash or eviction.
- **UNKNOWN:**
  - EXTENDED_SYS_STATE and SYS_STATUS availability;
  - stream rates;
  - tlogs;
  - per-phase altitude statistics.
- **Needs approval:**
  - the 5 s freshness value for manual decisions;
  - L1 option (a), (b) or (c);
  - Appendix A.
