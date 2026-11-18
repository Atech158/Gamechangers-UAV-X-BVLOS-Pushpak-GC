# Phase 2D-FIX: paused 2026-11-04 at the user's request (not a final report)

State: no simulator running, container stopped, nothing committed. Backup: /home/azureuser/uavx-phase2dfix-backup-20261104T180324Z/

Done: code changes and mocked tests; live session A (L1 battery return, L2 GPS loss, L3 link loss, L4 low energy), in evidence/live/sessionA/.

Remaining, in order:
1. Fix the BatterySafetyMonitor flip-flop found live in L4: below the critical level, state alternates between
   RTH_REQUESTED and CRITICAL_BATTERY every tick (1276 "Critical battery" lines in L4 mission_console.txt, inflated counters). Add a test.
2. Session B, overlay live test (user approved "build it and test it live"; re-confirm before flying):
   docker start; re-create /tmp/uavx_phase2dfix/ in the container (official parm, config/uavsim_link_failsafe_overlay.parm,
   evidence/live/forest_rescue_overlay.yaml); uavsim up --team pushpak_practice_phase2dfix; verify --live; copy the manifest;
   passive_monitor on udpin:127.0.0.1:14750; evidence/tools/live_run.sh L5_overlay evidence/live/configs/overlay.yaml <manifest> <monitor> overlay
   Check the boot dump shows MAV_GCS_SYSID=250 and FS_GCS_ENABLE=5. Then uavsim down, docker stop.
3. Full regression on both interpreters, by category, saved to evidence/.
4. Write PHASE_2D_FIX_IMPLEMENTATION_REPORT.md with the 16 required sections and the declaration.

## Open item from the pause: session A was not closed cleanly
My `uavsim down` call omitted its required scenario argument and failed (rc=2, evidence/live/sessionA/03_down.txt). My script carried on regardless:
it removed the staged files and ran `docker stop`, which killed the still-running simulator (exit 137). The vehicle was already landed and disarmed.
Effect: run log uavsim_runs/pushpak_practice_phase2dfix_20261104T182121Z is unpacked and has no .tar.gz. Nothing was handed in.
To close it on resume: start the container, re-copy forest_rescue_official.yaml, run `uavsim down /tmp/uavx_phase2dfix/forest_rescue_official.yaml`, and record the result.
If that does not close it, ask the team; do not open ground_truth.json. Record this incident in the report.
