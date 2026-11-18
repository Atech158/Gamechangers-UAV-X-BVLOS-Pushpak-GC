# Missing Assets and Dependencies Audit

| | |
|---|---|
| Audit date | 2026-11-18, about 09:08–09:30 UTC |
| Environment | Azure VM `techfest-Main` (IMDS: Central India, Standard_D16as_v5, zone 2, OS disk `Techfest`, 128 GB Premium_LRS). Guest hostname `techfest`. Ubuntu 26.04.1 LTS, kernel 7.0.0-1020-azure, x86_64 |
| Repository | `/home/azureuser/uavx-project`, branch `run-env`, HEAD `5378402` |
| Mode | Read-only. Nothing was modified, installed, started or downloaded. Only files under `reports/` were written |
| Auditor | Claude Code (Opus 5.5) |

**Status labels:**
- **VERIFIED:** present and inspected in this audit.
- **REPORTED:** described by earlier reports; not checked here.
- **BLOCKED:** could not be inspected.
- **UNKNOWN:** not enough evidence.

## 1. Summary

| Area | Result | Status |
|---|---|---|
| Missing source files or unresolved imports | 0 syntax errors in 152 files. 91 of 92 `uavx` modules import. 1 fails: `uavx.dashboard.backend`, because ROS 2 `rclpy` needs `lark` | VERIFIED |
| Broken symlinks | None in the repository. One stale PulseAudio runtime link in `~/.config` (harmless) | VERIFIED |
| Missing model artefacts | M000 `best.pt` and `yolo11n.pt` are present; their sha256 prefixes match the AI-01 reports (`96f60795…`, `0ebbc80d…`). No model is integrated into the mission repository (by design so far) | VERIFIED |
| Missing simulator assets | The official container image (18 GB) is present. The `meity_uav_challenge` container exists but is **Exited (137) 10 days ago**. The UAVSim workspace is at `d42d39e`. The official parm sha `82fca059…` is present in 3 copies | VERIFIED (presence only; nothing launched) |
| Evidence referenced by the five handoff documents | 226 path references. 175 resolve directly, 45 resolve by name or glob, and the 6 apparent misses were located by hand. **No referenced evidence is missing** | VERIFIED |
| Evidence checksum manifests | 26 manifests checked; **no listed file is missing**. Mismatches are explained in §4 | VERIFIED |
| Absolute paths to the old VM | No reference to another host, domain or region anywhere in the repository's text files. The 20 absolute `/home/azureuser/...` paths in code and config all exist, except one generated output path (§3) | VERIFIED |
| Uncommitted Git work | **Only 19 of 119 Python files under `src/uavx/` are tracked by Git.** 171 status entries (14 modified, 25 deleted, 132 untracked). There has never been a fetch (`.git/FETCH_HEAD` is absent) | VERIFIED; **HIGH risk** |
| Important files outside the repository | Several, including the unversioned AI-01 workspace (§5) | VERIFIED; **HIGH risk** |
| Service definitions | None for the project. No user crontab. The only auto-starting item is the Label Studio container (restart policy) | VERIFIED |
| Configuration templates | All 9 mission YAMLs parse and load. The competition profile loads | VERIFIED |

## 2. Dependencies

| Item | Finding | Status |
|---|---|---|
| Python venv | `~/uavx-env`, Python 3.14.4, pip 26.2.1, 256 packages. `uavx` 0.1.0 installed in editable mode from this repository | VERIFIED |
| Core runtime | pymavlink 2.4.49, numpy 2.5.2, OpenCV 5.0.0 (`cv2.aruco` imports), PyYAML 6.0.3, mavsdk 3.17.2, scipy 1.18.1, pandas 3.0.6, pytest 9.1.1 | VERIFIED |
| `pip check` | One inconsistency: `launch-ros 0.29.9 requires osrf-pycommon, which is not installed`. This is a ROS package on the path; it does not affect the mission stack or the tests | VERIFIED; LOW |
| Missing for the dashboard | `lark` (a ROS 2 `rclpy` dependency), so `uavx.dashboard.backend` cannot import | VERIFIED; LOW (legacy dashboard) |
| Missing for object detection | No torch, ultralytics or onnxruntime in `~/uavx-env`. AI-01 uses a separate `.venv-yolo` (1.5 GB) in `~/uavx-dataset-generator` | VERIFIED; expected, but needed before integration |
| Host ROS 2 | `/opt/ros/lyrical` (ROS_DISTRO=lyrical), with a Gazebo `gz` CLI vendored in it. The mission stack does not use host ROS | VERIFIED |
| Simulator toolchain | Inside the container image: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic 8.15, ArduCopter V4.7.1, MAVProxy 1.8.75. **Not re-verified: the container was not started** | REPORTED (Phase 2C) |
| Docker | 29.9.1, daemon active. Images: `theamanansari/meity-uav-challenge:latest` (`fffd75d1b83d`) and `heartexlabs/label-studio:1.13.1` | VERIFIED |
| Static analysers | ruff, pyflakes, flake8, mypy and pylint are not installed. None were installed (read-only rule) | VERIFIED: static analysis BLOCKED |
| PX4 (Stage 1 legacy) | `~/PX4-Autopilot` at `6e881aa`, clean, 2.8 GB. Referenced only by legacy scripts | VERIFIED |

## 3. Broken or stale references

| Reference | Where | Finding | Severity |
|---|---|---|---|
| `/home/azureuser/uavx-project/uavx_first_20_images.zip` | `scripts/compliant_autonomous_image_collector.py:49` (output path) | The file is not in the repository. The same-named zip exists at `~/uavx-dataset-generator/uavx_first_20_images.zip` (11.2 MB). It is an output path that the script writes, so nothing is broken | LOW |
| `config/competition_constraints.yaml` `fleet_size: 1` | Team profile | Stale relative to Phase 2F (2 vehicles). The cross-check of the short-hop config against the profile reports no finding, because the fleet comes from the manifest at runtime | LOW |
| Handoff shorthand `evidence/gpu_benchmark/scripts/` | Handoff §2.11 | Actual path: `phase_reports/phase_2E/evidence/gpu_benchmark/scripts/` (present) | Info |
| `test/params.yaml` | Handoff §1.2 | Actual path: `~/meity_grand_challenge/test/params.yaml` (present: R_SAFE 20, R_COMM 50, T_MAX_BATTERY 20) | Info |

## 4. Checksum manifests under `phase_reports/` (26 files)

| Class | Result | Interpretation |
|---|---|---|
| `backup_before_*/SHA256SUMS` (13) | Every content file OK. Some list `SHA256SUMS` itself, and that one line always fails | Backups are intact |
| `step_2F_1c_E/SHA256SUMS_after_2F_1c_E` | 10/10 OK | **The current source files match the state recorded at the end of Step E** |
| `runbook_rev5_validation/SHA256SUMS_after_runbook_rev5` | 5/5 OK | The runbook, notes and checkpoint match revision 5 |
| Earlier `SHA256SUMS_after_*` (1a … 1c-D, paused) | 0 missing. Between 2 and 5 FAILED each | Each is a point-in-time snapshot; later steps changed those files. Expected, and consistent with the Step E manifest |
| `step_2F_1c_D/good`, `step_2F_1c_E/good` | All OK | Mutation-test reference copies are intact |

## 5. Important assets outside the repository (all on this VM's OS disk)

| Path | Size | Content | Versioned? | Risk |
|---|---|---|---|---|
| `~/uavx-dataset-generator/` | 2.3 GB | AI-01: renders, **human-reviewed labels**, Label Studio SQLite (`labelstudio/data`, 2.6 MB), datasets v001/v002/val, M000 weights, reports | **No: not a git repository** | **HIGH**: a single copy of human annotation work |
| `~/meity_grand_challenge/` | 80 MB | Official challenge repository (`d42d39e`) with 4 local changes, including the edited `gazebo-iris-gimbal.parm` (`2ce0d349…`) and `forest_rescue_headless.yaml`. Also holds UAVSim run logs if present | Git, dirty | MEDIUM |
| `~/UAV-X-BVLOS-references/` | 96 MB | Clean clones (`uavsim@a09359a`) and analysis reports 00–08 | Partly | LOW |
| `~/uavx-phase2{a,b,c,d,dfix,dfix-rev2,e}-backup-*` | 0.4–7.5 MB each | Pre-phase backups for 2A–2E | No | MEDIUM: rollback material |
| `~/uavx_full_backup/`, `~/uavx-submission/`, `~/uavx_evaluation_room/`, `UAVX_*Submission.zip`, `*.mp4`, `*.mcap`, `UAV-X_Resilient_BVLOS_Swarm_Challenge_*.zip` | 47 MB–267 MB | Stage 1 submissions and media | No | UNKNOWN (not inspected) |
| `~/uavx_project` | symlink | → `/home/azureuser/uavx-project` | — | — |
| `~/.ssh/` | 7 files | SSH configuration with a `Host pushpak-spot` alias. **Contents not read**, and must be preserved | — | HIGH if lost (worker access) |
| `~/.claude/projects/-home-azureuser-uavx-project/` | part of 110 MB | Session transcripts and memory used for the engineering history | No | MEDIUM |
| Docker image `meity-uav-challenge` | 18 GB | Can be pulled again from Docker Hub (REPORTED tag `latest`; the digest pinning is not recorded) | — | MEDIUM: `latest` may change upstream |

## 6. What this audit cannot establish
- **Unique files on the old VM** (`techfest`, OS disk `techfest_OsDisk_1_6e3d…`). It was not inspected, and no filesystem inventory or snapshot listing of it was provided. **BLOCKED.** See `AZURE_MIGRATION_READINESS_AUDIT.md` §3 for the disk-lineage evidence.
- **Unique files on the worker** `pushpak-spot` (`pushpak-spot-osdisk`, deallocated). Phase 2E reported that all worker evidence was copied back and hash-checked (REPORTED). Worker-only items reported earlier include `~/gpu_worker/` (the source copy) and `~/dartmt/` (DART clones). **BLOCKED.**
- **Contents of the GitHub remote** `Atech158/uavx-swarm`. No network calls were made. **UNKNOWN.**

## 7. Commands executed (all read-only)
```
pip check; pip list; pip show uavx
python -I -c "import cv2, cv2.aruco"
in-memory compile() of every .py in src/ scripts/ tests/ mcp_workspace_server/ and the root   # no .pyc written
per-module 'import uavx.<m>' in separate subprocesses, cwd=scratchpad, PYTHONDONTWRITEBYTECODE=1
find uavx-project -xtype l;  find ~ -maxdepth 4 -xtype l
grep -rIE 'cloudapp\.net|southindia|South ?Central|techfest\.' (repository text files)
grep of absolute /home/... paths in src scripts config tests; existence test of each
path-reference resolver over the five handoff .md files
sha256sum -c on every SHA256SUMS* under phase_reports (repository-relative and directory-relative)
sha256sum of parm files, the overlay and the AI-01 weights
git -C <repo> rev-parse / status --porcelain for sibling repositories
docker ps -a; docker images; docker inspect uavx_label_studio (mounts only)
du -sh of home-directory items; ls ~/.ssh (names counted only); grep '^Host ' ~/.ssh/config; crontab -l; systemctl list-unit-files
yaml.safe_load + uavx.config.load_mission_config on 9 configs; competition.load_profile / load_evaluation_params / check_mission_config
```

## 8. Recommended next actions
1. **Before any retirement**, make an off-VM copy of `~/uavx-dataset-generator` (at least `labelstudio/`, `datasets/reviewed*`, `datasets/uavx_yolo/`, `training/runs/`, `reports/`) and of the repository's untracked tree. With authorisation, commit or push the repository to a branch, or take a disk snapshot.
2. Record the digest of the container image (`docker image inspect --format '{{.RepoDigests}}'`) so it can be re-pulled exactly.
3. Before the worker is retired, decide whether `pushpak-spot-osdisk` has anything unique (`~/gpu_worker`, run archives).
4. Optionally install `lark` for the dashboard, and add a static analyser in a separate approved step.
