# AI-Integration-1, Stage 0: Backup Gate

| | |
|---|---|
| Date | 2026-11-18, 10:07–10:40 UTC |
| Environment | Azure VM `techfest-Main` (Central India, Standard_D16as_v5), Ubuntu 26.04.1. Repository `/home/azureuser/uavx-project`, `run-env` @ `5378402` |
| Rule applied | "If no verified backup exists, STOP before code modification" |

## Gate result: **FAIL. No mission code was modified.**

A verified off-VM copy exists for the reports only. There is no verified off-VM copy of the following:
- the mission source code;
- the git history;
- the AI-01 workspace;
- the human-reviewed labels;
- the Label Studio database;
- the model weights.

## 1. What exists off the VM (VERIFIED)

| Location | Content | Verification |
|---|---|---|
| rclone remote `box` (type Box), folder `PUSHPAK-UAVX/Reports/` | `phase_reports/` (1,077 files) and `reports/` (the 5 audit reports from this morning) | `rclone check <local> box:PUSHPAK-UAVX/Reports/<dir> --one-way` gave **0 differences**: 1,077 + 5 matching files (Box SHA-1). Run 10:08 UTC |
| `box:UAV-X Review` | Empty (0 objects) | `rclone size` |
| GitHub `Atech158/uavx-swarm` | Only commits up to `5378402` (2026-08-31): 19 of today's 119 `src/uavx` Python files | Local refs only. The remote itself was not queried (UNKNOWN whether it holds more) |
| Azure Backup | The VM has **no** Azure Backup snapshot extension (`/var/lib/waagent` lists only `VMAccessForLinux`). That points to no Azure VM backup of `techfest-Main`. Not proof: the vault was not queried | VERIFIED locally; vault UNKNOWN |

**Notes on how the Box folder was made:**
- The rclone configuration was created today at 09:24 UTC.
- Shell history contains only one rclone command, a placeholder: `rclone copy /your/actual/source/path box:PUSHPAK-UAVX/Reports`.
- The upload that put `phase_reports/` and `reports/` on Box was therefore made by some other route (UNKNOWN). Its content is nonetheless verified above.

## 2. What is not backed up off the VM (VERIFIED by measurement)

| Item | Path | Size | Files | Why it matters |
|---|---|---|---|---|
| Mission source, tests, config, scripts, root documents | `/home/azureuser/uavx-project` (excluding `phase_reports/`, `reports/`) | 245 MB (of which `src` 6.6 MB, `logs` 13.6 MB, media and zips the rest) | about 600 | 100 of 119 source files exist nowhere else |
| Git metadata | `/home/azureuser/uavx-project/.git` | 134 KB | — | Branch and refs |
| Human-reviewed labels and the Label Studio DB | `~/uavx-dataset-generator/labelstudio/` (data 2.8 MB, exports 3.9 MB) and `datasets/reviewed_*` | about 7 MB | — | **Irreplaceable human work** |
| Datasets (renders, YOLO exports v001–v003, val_b03_v001) | `~/uavx-dataset-generator/datasets/` | 325 MB | — | Renders can be regenerated in principle. The exports and val set are frozen references |
| Weights and evaluations | `training/runs/` (M000, M001, evals), `models/pretrained/yolo11n.pt` | 91 MB + 5.6 MB | — | M001 best.pt `c847a45d…0586`; M000 best.pt `96f60795…f338` |
| AI-01 reports and tools | `~/uavx-dataset-generator/reports/`, `tools/` | 17 MB + 0.4 MB | — | — |
| Render build outputs | `~/uavx-dataset-generator/build/` | 498 MB | — | Regenerable (lower priority) |
| Official repository local edits | `~/meity_grand_challenge` (4 changes) | 84 MB | — | Workspace parm edit and headless scenario |
| Python environments | `~/uavx-env` (950 MB), `.venv-yolo` (1.5 GB) | — | — | Recreate from the freezes below. Do not back up the binaries |
| Session history and memory | `~/.claude/projects/-home-azureuser-uavx-project/` | 43 MB | — | Engineering history |

## 3. Manifest produced (in this repository)

`reports/backup_manifest_20261118/`. Its own `SHA256SUMS` covers the files below.

| File | Content |
|---|---|
| `uavx_project_all_files.sha256` | sha256 of all 1,690 files in the repository, tracked and untracked, including `.git` (manifest folder excluded) |
| `ai01_workspace_excl_venv_and_secrets.sha256` | sha256 of 3,017 AI-01 files. Excludes `.venv-yolo/`, `labelstudio/credentials.env` and `labelstudio/data/.env` |
| `meity_grand_challenge_state.txt` | HEAD `d42d39e…`, the 4 local changes and their hashes |
| `pip_freeze_uavx-env.txt`, `pip_freeze_venv-yolo.txt` | Exact package versions to rebuild both environments |
| `container_image_digest.txt` | Image IDs and repository digests: `meity-uav-challenge` `sha256:fffd75d1…`, `label-studio` `sha256:9cc24ee2…` |

**Secret-bearing files were found and kept out of every manifest and upload.** They are named here; their contents were not read.
- `~/uavx-dataset-generator/labelstudio/credentials.env`
- `~/uavx-dataset-generator/labelstudio/data/.env`
- `~/.ssh/*`

`.mcp.json` holds only a command and its arguments. The test file `tests/test_workspace_intelligence_mcp.py` contains fake keys for its redaction test.

## 4. Proposed secure backup procedure (NOT executed; needs approval)

Box is already configured and verified working, so use it with **client-side encryption**: an rclone `crypt` remote layered on `box:`. The passphrase stays with the team, outside the VM and outside Box.

```bash
# 0. One-time (interactive, by the user): create crypt remote "boxcrypt" -> box:PUSHPAK-UAVX/encrypted
rclone config            # new remote, type crypt, remote = box:PUSHPAK-UAVX/encrypted, strong passphrase + salt

# 1. Mission repository incl. untracked files and .git (about 245 MB; media included)
rclone copy /home/azureuser/uavx-project boxcrypt:uavx-project_20261118 --links --checksum -P

# 2. AI-01 workspace, excluding the venv and secrets (about 0.5 GB without build/, 1 GB with it)
rclone copy /home/azureuser/uavx-dataset-generator boxcrypt:uavx-dataset-generator_20261118 \
  --exclude ".venv-yolo/**" --exclude "labelstudio/credentials.env" --exclude "labelstudio/data/.env" \
  --exclude "**/__pycache__/**" --checksum -P

# 3. Official repository local edits and session history
rclone copy /home/azureuser/meity_grand_challenge boxcrypt:meity_grand_challenge_20261118 --checksum -P
rclone copy /home/azureuser/.claude/projects/-home-azureuser-uavx-project boxcrypt:claude_history_20261118 --checksum -P

# 4. Verify (gate evidence): hash comparison through the crypt layer
rclone cryptcheck /home/azureuser/uavx-project boxcrypt:uavx-project_20261118
rclone cryptcheck /home/azureuser/uavx-dataset-generator boxcrypt:uavx-dataset-generator_20261118 \
  --exclude ".venv-yolo/**" --exclude "labelstudio/credentials.env" --exclude "labelstudio/data/.env" --exclude "**/__pycache__/**"

# 5. Restore drill (proves recoverability): restore to a scratch dir and compare with the manifests
rclone copy boxcrypt:uavx-project_20261118 /tmp/restore_test/uavx-project
(cd /tmp/restore_test/uavx-project && sha256sum -c /home/azureuser/uavx-project/reports/backup_manifest_20261118/uavx_project_all_files.sha256 --quiet)
```

**Complementary options** (cost and approval needed):
- an Azure **disk snapshot** of `Techfest`: fast, whole-disk, same region;
- with authorisation, pushing the code to a **private** branch of the existing GitHub repository. Never a public one, and never with `credentials.env`.

**Secrets** (`credentials.env`, `.env`, SSH keys) must not go to Box in plain text. If they need a backup, store them in the team's password manager.

**Gate pass criteria for the next attempt:** `cryptcheck` reports 0 differences for items 1 and 2, and the restore drill's `sha256sum -c` passes.
