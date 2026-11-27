# Harness handoff to P1.9 / P1.10

Harness evidence is from logical mock vehicles, not aircraft. `pushpak_harness/FINDINGS.md` at harness revision 4be0b89 records the following; the P1.9 branch changes the recovery-related orchestrator and resilience files, so no escalation fix is made here.

## Permanent command rejection

`failure_recovery`, seed 1, injects a permanent `command_reject` into one airborne vehicle. Dispatch continues to fail; recovery confirmation reports `BLOCKED` while that vehicle remains airborne. The same scenario's independently injected transient stuck condition clears and is recovered. Reproduce with `python -m pushpak_harness run --scenario failure_recovery --seed 1 --out /tmp/hxw_failure1` in the harness environment.

Proposed owner fix: inside the supervised recovery state machine, keep each command under the existing arbiter and identity, link, separation and geofence gates; record each rejection, retry a bounded number of times with configured backoff, then try an independently supported alternate recovery mode (LAND versus RTL) only when its existing safety checks pass. If neither can be delivered, explicitly raise an operator-intervention flag, retain the last known safe hold/loiter where command authority exists, keep monitoring and preserve `BLOCKED`/unconfirmed while airborne. Never claim a hold was commanded when uplink is unavailable, nor mark recovery confirmed without landed and disarmed evidence. Bound retries by configuration and the battery emergency state, not by weakening the latter.

Required deterministic tests: transient rejection then accepted recovery; permanent primary-command rejection with safe alternate accepted; permanent rejection of both paths yielding bounded retries, intervention evidence and `BLOCKED` while airborne; stale link or conflicting descent prevents alternate dispatch; critical battery still takes the existing emergency path. Assert all commands pass the arbiter and confirmation requires telemetry.

## Campaign recharge

Harness `full_campaign` seed 1 at the baseline reports `FLEET_EXHAUSTED` after a six-vehicle and a four-vehicle wave: `config/campaign_default.yaml` has `recharge_full_s: 0`, so no real charging time is modelled. The harness finding records three of ten markers delivered and exhaustion before the 1800 s spawn window. Branch `dev/p1-9` already changes campaign files; do not overwrite that work. Reproduce with `python -m pushpak_harness run --scenario full_campaign --seed 1 --out /tmp/hxw_campaign1`.

The owner must supply and use the actual configured full recharge time; zero means disabled, never instant recharge. Apply the evaluation `T_MAX_BATTERY` via `load_evaluation_params` / `apply_evaluation_params` to mission and campaign accounting; do not introduce literal endurance or recharge times. Test all ten identities can be scheduled, a positive configured recharge time delays availability by the calculated amount, zero never creates free energy, and a changed evaluation endurance changes the accounting.
