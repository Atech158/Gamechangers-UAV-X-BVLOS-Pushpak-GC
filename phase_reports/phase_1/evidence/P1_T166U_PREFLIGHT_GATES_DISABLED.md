# PREFLIGHT GATES DISABLED — owner t166u

## Summary

Ported the P1.4 preflight switches and wait for commandable telemetry to P1.5. Both switches default to true in code and are explicitly false in `config/p1_5_detector_search.yaml`; revisit them after Phase 1. The pre-arm route check is independently disabled without changing `enforce_min_separation`. Before dispatch, every vehicle in a wave must have a fresh heartbeat and position. With the telemetry abort disabled, an unavailable grounded, disarmed vehicle is marked TAKEOFF_FAILED after the climb timeout without a telemetry safety abort; identity faults and unavailable armed or airborne vehicles still trigger the safety event. The existing takeoff safety tick runs during the wait with an empty tasks dictionary, preserving supervision of armed and airborne vehicles. Live separation, geofence, battery, organizer limits, and in-flight stale telemetry protections were not disabled.

The detector config now points directly to `/home/azureuser/webots-v1/p12/venv-demo/bin/python` and retains the existing model path. The requested operator export could not be added to `/home/azureuser/grokbot_runs/pipeline/env_p15.sh`: that file is outside the writable workspace. For the operator to add there:

```bash
# Spot interpreter with ultralytics 8.4.212; the mission reads its path from the YAML.
export UAVX_OBJECT_PYTHON=/home/azureuser/webots-v1/p12/venv-demo/bin/python
```

The export is documentation only; the existing code reads `perception.object_python` from YAML and has no environment override. No mission or sidecar was launched in this verification.

## Targeted pytest tail

```text
PYTHONPATH=/home/azureuser/uavx-wt-p1.5-1km/src:/home/azureuser/uavx-wt-p1.5-1km /home/azureuser/uavx-env/bin/python -m pytest -q -p no:cacheprovider src/uavx/tests/test_p1_5_*.py src/uavx/tests/test_p1_5_preflight_wait.py
..........                                                               [100%]
10 passed in 0.44s
```
