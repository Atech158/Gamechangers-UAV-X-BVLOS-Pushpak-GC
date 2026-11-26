# P1.9 resilience report

STATUS: PARTIAL. Runtime: NOT_RUN. Source HEAD: 09b7dd5a30d12ab48a262470093ec5463f7330dc; follow-up changes are uncommitted. No flight or simulator was run.

ReportLink now models ACK loss or simulated transit delay independently of evidence delivery. Sources retain reports through bounded retries, and duplicate verified reports trigger another ACK while the GCS retains one verified receipt. Restart now rejects a record clock behind a completed wave, restores unresolved and delivered markers, and saves subsequent waves to the resumed record. The in-flight record continues to refuse automatic restart when recovery is unconfirmed.

P1.9: 12 passed, 2 strict xfailed. P1.8: 31 passed. Reporting and coverage module tests: 73 passed, 2 failed because this sandbox denied camera receiver sockets. Grokbot's external P1.7 rerun before these follow-up changes: 159 passed; the earlier sandbox-denied run is preserved separately. See evidence logs for commands and output.

A passes the offline model tests. B remains partial: synchronous blocking reporting can block the event loop and priority across relay/search is unproved. C remains partial: interrupted waves cannot reconcile external delivery and require recovery review. D remains partial: the blind-lane campaign test is scripted and does not prove model-fault integration. E remains open: no independent watchdog can invoke the existing async recovery during a blocked event loop; its strict xfail remains. F remains partial: the optional overlay specifies heartbeat-loss LAND when loaded with matching sysid, but actual autopilot behavior after process death is unverified; its strict xfail remains. No failsafe settings were changed.

## Parameter follow-up at 8a86200 (uncommitted)

STATUS remains PARTIAL; runtime NOT_RUN. Owner confirmed 100 m, and the official parameter file was updated. Both entry points now load the selected file at run start, log its path and values, and fail closed on missing or invalid parameters. The relay manager's default range now comes from mission configuration. P1.9: 15 passed, 2 xfailed; P1.8: 31 passed; competition, routing, reporting and relay mission module tests: 135 passed. See evidence logs.

The legacy relay route retains its separate 550 m rule for certain nodes when no explicit per-hop range is supplied; the report path does supply one. Search sweep configuration can explicitly override range and endurance. These paths are not fully dynamic. Relay legacy behavior was not altered because doing so changes established routing semantics and requires additional safety and regression analysis. No independent blocked-loop recovery was implemented: the existing supervised recovery is on the same asyncio loop and cannot run during a synchronous block. Reporting can still block that loop; B remains PARTIAL and E OPEN. A PASS (offline model), C PARTIAL, D PARTIAL, F PARTIAL remain as above. No simulator or flight was run.
