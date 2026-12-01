# P1.9 resilience and recovery

Offline preparation is partial. Runtime was not run and the card's fault-case acceptance is not demonstrated. The new single-searcher 1 km configuration and its contract test are preparation only; they do not authorize flight or establish recovery behavior. The two phase-specific preflight exceptions are documented in the YAML; in-flight safety code was not changed.

The new configuration test passed. Existing mocked suites produced failures and one run was interrupted; the first reproduced discrepancy concerns the expected final status after a safety stop. A separate link-failsafe suite was mistakenly attempted without scheduler confirmation, but local socket creation was denied. See [offline summary](evidence/P1.9_OFFLINE_SUMMARY.txt) and its referenced logs for exact commands, results, hashes, and outstanding prerequisites. No critical failure is waived.

The policy, handoff and schema files referenced by the card are absent from this worktree. Their requirements and result-schema compliance remain unverified. Flight requires the card's run-specific authorization, budget watchdog, pinned binary/config and scheduler coordination. Process-crash liveness detection alone cannot protect an airborne vehicle after process death.
