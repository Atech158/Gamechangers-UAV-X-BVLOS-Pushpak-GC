# GitHub Baseline Backup Verification

| | |
|---|---|
| Date | 2026-11-18 |
| Repository | `https://github.com/Atech158/UAV-X-BVLOS-TECHFEST.git` |
| Owner | `Atech158` |
| Branch | `main` |
| Local project | `/home/azureuser/uavx-project` (local branch `main`) |
| Local git remote name | `techfest` (new). The existing `origin` (`Atech158/uavx-swarm`) is unchanged |
| **Baseline commit** | **`244f11a8432e1ebaa4bf0b34ee1a27131b11526e`** |
| **Remote `main` after push** | **`244f11a8432e1ebaa4bf0b34ee1a27131b11526e`** (fetched remote-tracking ref and `git ls-remote` agree) |
| Final commit with this report | See §8. It is recorded in the commit that adds this file |
| Labels | VERIFIED, REPORTED, PLANNED, BLOCKED, UNKNOWN |

## 1. Pre-push state (VERIFIED, read-only inspection)

**Branch and history.** The user had already made two changes at 18:29 UTC today, before this task:
- committed `f7d87e2` "first commit", adding a one-line `README.md`;
- renamed the local branch `run-env` to `main`.

Local history: `749e99f` → `5378402` → `f7d87e2`.

**Earlier push to `uavx-swarm`.** The remote-tracking ref `origin/main` equals `f7d87e2`, and `git ls-remote origin` shows `f7d87e2` on `uavx-swarm` `main`. So `f7d87e2` was pushed to `Atech158/uavx-swarm`, not by this task. That repository was not touched here.

**Target repository** (`UAV-X-BVLOS-TECHFEST`):
- Before the push it had **no refs** (`git ls-remote` returned nothing, rc 0), so there was no history to conflict with. Nothing was overwritten. No force push, reset, squash or history rewrite was used.

**Authentication:**
- No `gh` CLI, token variable, `.git-credentials`, `.netrc` or credential helper is configured.
- SSH to GitHub is denied: the only key is the worker key.
- HTTPS works through the IDE's git credential bridge (`GIT_ASKPASS`, the Antigravity IDE git extension). No credential was read or printed.
- The SSH probe added GitHub's ED25519 host key to `~/.ssh/known_hosts` (accept-new).

**Visibility and ownership:**
- Ownership by `Atech158` is VERIFIED from the URL and from the authenticated access.
- *Private* is VERIFIED **indirectly**:
  - an anonymous request to `api.github.com/repos/Atech158/UAV-X-BVLOS-TECHFEST` returns **404**;
  - the anonymous web page also returns **404**;
  - authenticated git access succeeds.

  A public repository would answer 200 to both anonymous requests. The repository's `private` flag itself was not read: that would need an API token, and none is configured.

## 2. Included inventory (commit `244f11a`, remote tree 1,366 files)

| Area | Files on remote | Notes |
|---|---|---|
| `src/uavx/` | 141 (**119 Python modules**, of which `src/uavx/tests/` 33) | All 119 modules; previously only 19 were tracked. Includes the Phase 2B–2F flight safety code (`flight/` 14, `safety/` 6, `perception/` 6) |
| `tests/` | 1 | Workspace MCP tests |
| `config/` | 8 | Mission and UAVSim configurations, including `uavsim_2uav_short_hop.yaml` and the **disabled** overlay file `uavsim_link_failsafe_overlay.parm` (stored, not enabled) |
| `scripts/` | 26 | Mission runner and tools |
| `worlds/` | 3 | |
| `phase_reports/` | 1,081 (Phase 2F: 205) | Reports, runbooks and checksummed evidence, including evidence logs and six simulator `mav.tlog` files (largest 2.8 MB) |
| `reports/` | 19 | Audits, AI-integration reports, readiness review, revision 6 validation |
| `mcp_workspace_server/`, plugin manifests, root tools | 10 + root files | Project-owned tooling. `.mcp.json` holds only a command and its arguments |
| `datasets/uavx_rescue/batch_01/` | 4 PNG | Project-captured images (not downloaded) |
| `outputs/phase2/` | 30 images | Phase 2 camera and detection evidence |
| `scratch/` | 13 | Project test scripts and two PNGs |
| Root documents | handoff, inventory, roadmap and phase reports | |

Changes to previously tracked files recorded by the baseline:
- 15 modified files: flight and orchestrator modules, `pyproject.toml`, the tracked `logs/mission_metrics.json`, `.gitignore`;
- 25 deletions that were already present in the working tree: 19 stale `.pyc` files, `docs/{architecture,details,plan,tools}.md`, `scripts/run_single_px4_sitl.sh`, `scripts/test_single_uav.py`. They remain in history.

**Inventory match (VERIFIED):**
- after the commit, `git status --short` is empty, so every non-ignored file is committed;
- the remote tree equals the local `HEAD` tree (`HEAD^{tree}` == `techfest/main^{tree}`);
- 0 files on the remote match the excluded patterns (archives, media, `.pyc`, `.env`, credentials, `__pycache__`).

## 3. Excluded files and reasons (`.gitignore` extended; earlier rules kept)

| Excluded | Reason |
|---|---|
| `UAVX_Final_Submission.zip` (88.8 MB), `uavx_chatgpt_plugin.zip`, `*.tar.gz` (two 0.1 MB worker benchmark archives) | Archives and large binaries; the contents are not reviewable |
| `*.mp4`, `*.webm` (6 videos, 5.5–31.2 MB) | Media |
| `*.mcap` (3 Foxglove recordings, 1–2 MB) | Binary telemetry recordings for visualisation |
| `**/prof/*.data` (3 `perf` captures) | Binary profiler captures (host-specific) |
| `/logs/` (root runtime logs; `logs/mission_metrics.json` stays tracked), `scratch/*.log` | Generated runtime output. Evidence logs under `phase_reports/` are explicitly re-included |
| `__pycache__/`, `*.pyc`, `.pytest_cache/`, `.venv*/`, `uavx-env/` | Caches and environments |
| `.claude/` | Local tool state |
| Secret patterns: `.env*`, `*.env`, `credentials*`, `*.pem`, `*.key`, `id_*`, `.netrc`, `.git-credentials` | Never commit. No such file exists in the project |
| Model weights: `*.pt`, `*.pth`, `*.onnx`, `*.engine`, `*.weights` | Not project source. None in the project; the AI-01 weights live outside it |

**Outside the project, not part of this repository:**
- `~/uavx-dataset-generator`: the AI-01 workspace, labels, Label Studio DB and weights;
- `~/meity_grand_challenge`: the official repository with 4 local edits;
- the Python environments;
- `~/.ssh`.

## 4. Secret scan (values never printed)

The scanner covered:
- PEM private-key blocks;
- GitHub, AWS, Slack, OpenAI/Anthropic and Google API keys;
- JWTs and Azure storage keys or SAS strings;
- Label-Studio-style tokens;
- assigned `password`/`secret`/`token`/`api_key` values;
- Azure subscription identifiers in context;
- sensitive file names;
- the user's private e-mail address (counted only).

| Scope | Findings | Assessment |
|---|---|---|
| All 1,391 proposed paths (raw file contents) | 3, all in `tests/test_workspace_intelligence_mcp.py` (lines 38 and 76: two `sk-`-style strings and one `password =`) | **False positives.** Dummy fixtures for the redaction test, each containing obvious dummy markers (characterised by length and marker, values not shown) |
| Staged diff (`git diff --cached --binary`) | The same 3, plus 1 in `phase_reports/phase_2D_FIX/evidence/live/sessionB/mav.tlog` | The extra hit comes from git's base85 encoding of the binary diff. The raw file scans clean. **False positive** |
| Existing history (`git log -p --all`: `749e99f`, `5378402`, `f7d87e2`) | 0 | Clean |
| Commit author e-mails in history | Private e-mail not present (author `Ubuntu <azureuser@<host>>`) | — |
| Azure subscription, tenant or VM ids in context | 0 lines | — |
| Public IPv4 addresses (informational) | Package version strings in pip freezes and logs. One hardcoded public-IP fallback URL in `src/uavx/telemetry/mobile_audio_server.py:591` | Not a credential. The worker's address (a private `172.16.x.x`) appears in no committed file |

**Result: no credential found in the proposed files or in the history. The push was allowed.**

## 5. Push and verification (VERIFIED)

- `git push techfest main:main`, a normal push: `* [new branch] main -> main`, rc 0.
- `git fetch techfest`. Then:
  - `git rev-parse HEAD` = `git rev-parse techfest/main` = `git ls-remote techfest refs/heads/main` = `244f11a8432e1ebaa4bf0b34ee1a27131b11526e`;
  - the trees are identical.
- Key directories present on the remote: `src/uavx/flight`, `safety`, `perception`, `tests`; `config`; `scripts`; `tests`; `worlds`; `phase_reports/phase_2F`; `reports`; `mcp_workspace_server`.
- The local `main` upstream was **not** changed: it still tracks `origin/main`. Pushes to the backup use `git push techfest main`.

## 6. Commit metadata

- **Author identity:** the commit uses git's implicit identity on this VM, `Ubuntu <azureuser@<host>>`, the same as the user's own `f7d87e2`. No global or local git config was changed. The commit message ends with the requested co-author line.
- **Not an approval:** the commit message states that committing is not validation or authorization to fly. Phase 2F safety code is mock-tested only.

## 7. Outstanding backup limitations

1. **Not in this repository** (by design, §3): the AI-01 workspace, including the human-reviewed labels, the Label Studio database and the M000/M001 weights; videos and archives; the official repository's local edits; Python environments; secrets. They still have **no verified off-VM copy** apart from what is on Box (`reports/AI_INTEGRATION_BACKUP_GATE.md`). The encrypted Box procedure is still unexecuted.
2. **Private flag** verified indirectly only (§1).
3. **Repository consistency:** `Atech158/uavx-swarm` (`origin`) received the user's `f7d87e2` earlier but not this baseline. The two repositories now differ, so `UAV-X-BVLOS-TECHFEST` is the complete one.
4. **History scope:** the backup holds the history from `749e99f`. Development before that is not in git.
5. **Credential path:** pushes depend on the IDE git credential bridge being active. A future session without the IDE needs a configured credential, such as `gh auth login` run by the user. Without one, a push will fail; that would be reported as PUSH BLOCKED.

## 8. Final push for this task

The three reports of this task (this file, `PHASE_2F_REV6_INDEPENDENT_REVIEW.md` and `PHASE_2F_APPENDIX_A_READINESS.md`) are committed on top of `244f11a` and pushed the same way. The pushed SHA is reported in the task's final message, after remote verification. If this paragraph is on the remote, that push succeeded.
