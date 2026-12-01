# P1.10 full mission — offline preparation

Verdict: **PARTIAL**, runtime **NOT_RUN**, official acceptance **NOT_DEMONSTRATED**, **not ready for full-mission simulation**. Source branch `dev/p1.10-1km`, HEAD `2ec7c9d0d1034eea63ba309da76a87bf7a373cef`; artifacts are uncommitted. This is configuration preparation, not an autonomous campaign result.

The candidate selects ten vehicles, two relays and low-altitude ArUco confirmation. Search and coverage geometry are derived from the manifest ROI; the campaign fence and GCS location are configured, as are the planner budget, 20 m separation and live separation enforcement. The two t166u preflight flags are disabled in this phase configuration alone; their code defaults remain on. Relay feasibility and runtime geometry binding have not been demonstrated.

The existing fleet-route planner rejects low-altitude verification because safe interrupted returns from verification approaches have not been validated. The candidate deliberately requests both capabilities and is therefore blocked before flight, preserving the safety gate. A safe implementation and validation of this interaction is needed before a full campaign can be attempted. The P1.9 harness handoff identifies unresolved campaign recharge and recovery issues; their current status must be established. The final dynamic POI, image-to-ArUco-to-multihop receipt, deadlines, ten confirmed reports, recovery, energy, separation, RTF and judge records remain unproven.

The card references policy, competition rules, handoff and schema files that are absent from this checkout: `policies/AGENT_CONSTITUTION.md`, `context/COMPETITION_RULES.md`, `context/RECENT_2026_11_25_HANDOFF.md`, and `schemas/phase_result.schema.json`. Their requirements and result-schema compatibility cannot be verified. Runtime additionally requires run-specific user authorization, a budget watchdog, pinned binary and config, and an exclusive scheduler slot. No simulator was started and no vehicles were armed.

Offline validation command:

```sh
PYTHONPATH=/home/azureuser/uavx-wt-p1.10-1km/src:/home/azureuser/uavx-wt-p1.10-1km /home/azureuser/uavx-env/bin/python -m pytest -q src/uavx/tests/test_p1_10_1km_config.py src/uavx/tests/test_p1_6_1km_config.py src/uavx/tests/test_p1_5_preflight_wait.py src/uavx/tests/test_p1_6_ten_uav_search_verification.py src/uavx/tests/test_phase1_6_mission_verification.py src/uavx/tests/test_phase2h_1_relay_plan.py src/uavx/tests/test_p1_5_mission_reporting.py src/uavx/tests/test_planner_budget_override.py
```

41 passed; see `evidence/P1.10_offline_tests.txt`. Initial run: 1 failed, 40 passed because the test assumed live separation defaulted on. The candidate now explicitly enables it; the initial output remains in `evidence/P1.10_offline_tests_initial.txt`. These tests do not constitute simulator evidence.

SHA-256: config `5339095e98274cf8e87a75bd496a9ddd491d33f7cd232a59c4ab82832e1b5b69`; new test `ee7ba393fda30efe7c10a2c358e83f3d992e6e594fb322eec6df4d0b66c268a0`; final test log `53d23ed921fdafea6cb330120682f34f4fdc378254f8baa870e1ce63fd62df3a`.
