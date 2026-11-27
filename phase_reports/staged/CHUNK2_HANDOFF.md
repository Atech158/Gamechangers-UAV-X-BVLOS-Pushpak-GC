# Chunk 2 handoff — DONE

PROVISIONAL — pending organizer written confirmation. This implements the opt-in staged departure/return cycle. It is not flight authorization: `STAGED_BUDGET_NOT_IMPLEMENTED` remains, real stopping trials and organizer confirmation are outstanding, and live separation acceptance remains PROVISIONAL because the 1.5 m position uncertainty is assumed.

## Return and recovery

After the staged departures reach HOLDING, the provisional staged cycle enters recovery directly; it does not run the placeholder short-hop or search, whose concurrent movement is outside the serial-holder model. Non-staged profiles retain their existing flows. In normal staged recovery, the existing recovery watch and landing scheduler run with a reverse-sysid queue. Reverse departure order preserves the holder/track pairs checked on departure; the return gate checks the live holder positions and complete reverse track and descent column again, with the required stopping margin and holder inflation. The scheduler's link, protected-zone, battery-priority and emergency checks remain in effect; if it chooses a different priority, staged release is withdrawn and the guarded scheduler handles recovery.

The executor follows HOLDING → RETURN_GATE → RETURNING via the reverse exit track at layer altitude → DESCENDING via GUIDED to the configured 3 m handover → LANDING → LANDED → DISARMED. It refreshes the gate immediately before dispatch. LAND uses the existing gated backend `land` path, after another complete remaining-column check; it requires fresh ON_GROUND evidence and fresh disarmed state before the scheduler releases the next aircraft. During GUIDED movement a fresh predicted breach uses cooperative drain and gated `hold`; stale or degraded telemetry latches the release block and does not issue a blind hold. During non-interruptible LAND a fresh predicted breach can only hold other fresh, commandable GUIDED aircraft; it is recorded as an intervention and does not claim guaranteed separation. GPS health additionally requires a 3D fix and at least six satellites, with 255 treated as unknown.

On a safety stop or an aborted GUIDED return, the mover is held when telemetry is fresh, or continues to its already-cleared target when degraded. For the supervised guarded recovery handoff, fresh guided holders are commanded to hold through the existing gate, then the system waits for the fleet to be stationary before the existing LandingScheduler releases guarded returns one at a time. Stale/degraded health latches the block on further releases; existing autonomous failsafes continue. Emergency LAND or guarded return is not interrupted. Unknown parked-aircraft telemetry blocks staged return. The staged safety loop remains active throughout recovery.

The measurement helper checks staged fleet health before and after a climb-abort trial, marks a stale/degraded trial INVALID and latches the remaining trial block; the cooperative interruption rechecks health after draining before dispatching hold. `config/staged_stop_budget.template.json` is deliberately incomplete and labels the 1.5 m uncertainty `ASSUMED_CONFIG`; it contains no invented measurement. The stopping budget validation and `STAGED_BUDGET_NOT_IMPLEMENTED` continue to refuse flight until the separate budget work is complete.

## Verification

All tests use fake backends/samples and no sockets. The return executor tests use `~/grokbot_runs/oa_inputs/webots_v1_n10_manifest.json` via the real-manifest fixture. They cover a full serial ten-vehicle departure and return, withholding the next release until touchdown and disarm, both stop positions followed by guarded serial recovery, a fresh predicted-breach abort and guarded handoff, stale telemetry without blind hold, and a parked obstacle at every descent column. Decision tests cover stale, GPS/EKF and insufficient-margin refusals, GUIDED-descent breach, LAND non-interruption, and independent landed/disarm evidence.

- Staged focused suite: **83 passed**.
- Requested three legacy fleet/safety/recovery-supervisor files: **128 passed**.
- Additional flight-integrity and telemetry-evidence files: **54 passed**. A follow-up recovery-supervisor and staged-executor run: **60 passed**.

No SITL, sockets, push, or commit was used. No live separation verdict is claimed.
