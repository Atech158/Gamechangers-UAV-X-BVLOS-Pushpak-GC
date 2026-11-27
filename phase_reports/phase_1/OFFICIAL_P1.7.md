# P1.7 — Multihop evidence delivery

**Owner:** MISSION Claude Code only. **Risk class:** FLIGHT. **Initial state:** BLOCKED pending prerequisites. **Source-of-truth:** `context/RECENT_2026_11_25_HANDOFF.md` plus actual git.

## Exact objective
Relay topology and link cutoff from effective R_COMM, direct GCS rule separate, actual GCS ACK, delivery latency from lower confirmation to receipt, store-forward.

## Prerequisites
- Review `policies/AGENT_CONSTITUTION.md`, `context/COMPETITION_RULES.md`, phase-specific dependencies, and current branch + full SHA.
- Run no shared-port suite until peer scheduler confirms exclusive slot; use isolated worktree.
- **For FLIGHT tasks:** no runtime or flight without a run-specific user-approved authorization plus budget watchdog and pinned binary/config.

## Allowed scope
Implement or verify only existing mission workstream-owned files and tests. Inspect peer work read-only. Do not rewrite organizer world generation, change main, exfiltrate secrets, or bypass fail-closed checks.

## Expected artifact
`P1_7_GCS_LINK_REPORT.md` and machine-readable result `evidence/P1.7_RESULT.json` (schema `schemas/phase_result.schema.json`). Include commit SHA, tests and exact logs, hashes, dependency status, failures and unresolved rules.

## Acceptance criteria
Each hop traced and <10sim-s when connected; isolated/late packets accurately FAIL.

## On PARTIAL/FAIL
Read approved context, identify smallest safe repair, perform at most 2 bounded offline repair attempts (per `policies/DECISION_AUTHORITY.md`), never tune safety gates to force PASS. If ambiguous, externally costly, security-sensitive or tied to flight/competition rule, STOP + escalate. Preserve evidence and perform shutdown workflow.

## Next phase
Only the policy scheduler may choose a next phase after verified PASS and required approvals. Passing this card does not implicitly authorize starting any Azure VM or arming aircraft.
