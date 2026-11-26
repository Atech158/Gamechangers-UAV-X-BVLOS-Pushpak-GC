# P1.9 resilience report

STATUS: PARTIAL. Runtime: NOT_RUN. Source HEAD: 6c364879f7a9327b354e8597e55e9940062a67ce; worktree contains uncommitted changes. No flight or simulator was run.

Campaign persistence now writes the selected vehicles as in-flight and unconfirmed before invoking a wave, clears them only after confirmed safe recovery, and refuses restart while any remain. This makes a process-death record conservative; it does not reconcile reports or prove aircraft state. The new offline test interrupts the runner with `SystemExit`, reads the pre-launch record and checks restart refusal.

P1.9: 8 passed, 2 strict xfailed. P1.7: 157 passed, 2 failed: both reporting integration tests required a camera receiver socket denied by this sandbox (`Operation not permitted`). P1.8: 31 passed. Commands and full outputs are in the evidence logs. The P1.8 suite also covers the changed campaign module.

A–F remain partial or open as detailed in P1_9_FAULT_MATRIX.md. In particular, ACK delay/loss is not independently modeled, flight safety priority is not fully demonstrated, restart reconciliation and cross-wave sensor-fault coverage are incomplete, and no independent safety-tick watchdog exists. The optional autopilot overlay specifies heartbeat-loss LAND only when loaded with matching heartbeat sysid; configuration is not proof of external autopilot behavior after process death. Runtime validation remains necessary. No failsafe settings were changed.
