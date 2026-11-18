# Azure Migration Readiness Audit

| | |
|---|---|
| Audit date | 2026-11-18, 09:08 UTC onwards |
| Auditor | Claude Code (Opus 5.5), read-only |
| Active VM | `techfest-Main`: verified through the Azure Instance Metadata Service (IMDS) |
| Repository | `/home/azureuser/uavx-project` |
| Related reports | `CURRENT_CODEBASE_HEALTH_AUDIT.md`, `MISSION_READINESS_GAP_ANALYSIS.md`, `MISSING_ASSETS_AND_DEPENDENCIES.md`, `AZURE_RESOURCE_RETIREMENT_CHECKLIST.md` (same directory) |

**Status labels:**
- **VERIFIED:** present and inspected.
- **REPORTED:** stated by earlier reports.
- **BLOCKED:** could not be inspected.
- **UNKNOWN:** insufficient evidence.

## 1. Conclusion
- **The active VM has everything needed to continue development.** All of the following are present and intact:
  - source code;
  - tests;
  - phase reports and evidence;
  - configuration;
  - the official simulator image and workspace;
  - AI-01 data and weights;
  - the Python environment;
  - the worker SSH alias.
- **Integrity checks pass.** The checksums recorded at the end of Phase 2F Step E and runbook revision 5 match the current files.
- **The migration itself happened earlier than the brief assumes.** Local evidence shows this OS disk began on a smaller VM and has run on `techfest-Main` since **2026-11-01 18:32 UTC**. Phases 2B–2F (2026-11-02 → 11-16) and AI-01 were all done on `techfest-Main`. The earlier VM ran on this disk lineage from 2026-08-31 to 2026-11-01; that covers the Stage 1 "Phase 0–4" work and Stage 2 Phases 1–2.
- **Completeness cannot be established.** It cannot be shown that the old VM holds no unique files, because the old VM, its disk and the backup vault were not inspected. That is **BLOCKED** (§3).
- **Development on this VM is fragile.** Most work is uncommitted and the AI-01 workspace is unversioned. Both are single copies on this disk.

## 2. Active environment (VERIFIED)

| Item | Value | Command |
|---|---|---|
| Azure identity | name `techfest-Main`, location CentralIndia, zone 2, size Standard_D16as_v5, resource group `Techfest`, OS disk `Techfest` (128 GB, Premium_LRS), no data disks, no image reference (created from a disk), vmId prefix `69f23d1d…` | `curl -H Metadata:true http://169.254.169.254/metadata/instance?api-version=2021-02-01` (only non-secret fields printed) |
| Guest hostname | `techfest`, inherited from the disk. **It does not identify the Azure VM** | `hostname` |
| OS | Ubuntu 26.04.1 LTS; kernel 7.0.0-1020-azure; x86_64 | `/etc/os-release`, `uname -r -m` |
| CPU / RAM | 16 vCPU AMD EPYC 7763; 62 GiB | `lscpu`, `free -h` |
| Storage | `/` ext4 124 GB, 44 GB used (36%); `/boot` 989 MB; `/boot/efi` 105 MB | `df -hT` |
| Uptime | Booted 2026-11-18 08:58 UTC | `uptime -s` |
| Repository | `/home/azureuser/uavx-project`; branch `run-env`; HEAD `5378402` (2026-08-31); remote `origin` = `github.com/Atech158/uavx-swarm`; never fetched (no `FETCH_HEAD`); 0 stashes; 171 status entries at audit start (14 M, 25 D, 132 ??) | `git rev-parse`, `git status --porcelain -z` |
| Python | `~/uavx-env` Python 3.14.4, pip 26.2.1, `uavx` editable install | `pip show uavx` |
| ROS 2 (host) | `/opt/ros/lyrical` (not used by the mission stack) | `ROS_DISTRO` file |
| Gazebo (host) | `gz` CLI vendored under `/opt/ros/lyrical`. The simulator itself runs in the container | `which gz` |
| ArduPilot | Only inside the container image (V4.7.1, REPORTED by Phase 2C). Not on the host | — |
| Docker | 29.9.1, active. `meity_uav_challenge` **Exited (137) 10 days ago**. `uavx_label_studio` running (auto-restart) | `docker ps -a`, `docker images` |
| Project directories | `src/uavx` (20 subpackages, 119 .py), `scripts/`, `config/`, `tests/`, `phase_reports/` (36 MB), `worlds/` | `ls`, `find`, `du` |

## 3. Disk-lineage evidence (VERIFIED locally; interpretation marked)

| Evidence | Value |
|---|---|
| systemd journal on this disk | 63 boots, first 2026-08-31 18:12 UTC |
| cloud-init instance records | `8c193b0d…`: created 2026-08-31 18:12, last touched 2026-11-01 18:32. `69f23d1d…` (= this VM's vmId): created **2026-11-01 18:32:22** |
| cloud-init log (since 2026-11-14) | Every boot targets `69f23d1d…`, `new=False` |
| Boot −25, 2026-11-01 09:38–10:08 | 4 present CPUs, about 16 GB RAM: **the earlier VM's last recorded boot** |
| Boot −24, 2026-11-01 18:32 | 16 CPUs, about 64 GB: **first boot on `techfest-Main`** |

**Interpretation:**
- **Probable:** a copy (snapshot or disk copy) of the earlier VM's OS disk was made after 2026-11-01 10:08 and attached to `techfest-Main`.
- **Not provable locally:** that the earlier instance `8c193b0d` is the VM named `techfest` in South Central India. Its stored metadata was overwritten at the first boot on the new VM. This is consistent with it: older documents record a 4 vCPU/16 GB host.

**Consequence for retirement:**
- **Copied:** everything that existed on the old disk up to the copy point should be on this disk.
- **Not visible from here:**
  - anything written on the old VM **after** the copy (if it was ever started again);
  - anything on its **data disks** (if any);
  - anything in **other Azure resources**.

  These are **UNKNOWN**.

## 4. Migration integrity summary

| Check | Result | Status |
|---|---|---|
| Source syntax | 152 files compile, 0 errors | VERIFIED |
| Imports | 91/92 `uavx` modules import. `uavx.dashboard.backend` fails: `lark` is missing for ROS `rclpy` (legacy dashboard) | VERIFIED |
| Offline test suite | See `CURRENT_CODEBASE_HEALTH_AUDIT.md` §3 | VERIFIED |
| Repository unchanged by the audit | sha256 of all 1,655 files and `git status` were captured before and compared after (health audit §6) | VERIFIED |
| Evidence and checksums | All 26 manifests: no missing files. Step E and rev 5 manifests fully match | VERIFIED |
| Handoff references | 226 path references, all located | VERIFIED |
| Old-VM absolute paths | None | VERIFIED |
| Broken symlinks | None in the repository | VERIFIED |
| Models | M000 and YOLO11n weights present; hashes match AI-01 reports | VERIFIED |
| Simulator assets | Image and UAVSim workspace present. Official parm `82fca059…` present. Workspace parm still the locally edited copy (`2ce0d349…`) | VERIFIED |
| Services | No project systemd units or cron jobs. Label Studio container auto-starts | VERIFIED |
| Uncommitted work | 100 of 119 `src/uavx` Python files untracked; all reports untracked; last push 2026-08-31 | VERIFIED: **HIGH risk** |
| Outside-repository assets | `~/uavx-dataset-generator` (2.3 GB, not git), `~/meity_grand_challenge` (dirty), phase backups, submissions, `~/.ssh` | VERIFIED: **HIGH risk** |
| Old VM contents | Not inspected | **BLOCKED** |
| Worker `pushpak-spot` contents | Not inspected. 2E reported that its evidence was copied back | **BLOCKED / REPORTED** |
| Backup vault | Not queried | **BLOCKED** |

## 5. Risks

| Risk | Severity | Note |
|---|---|---|
| Single copy of uncommitted code, reports and AI-01 labels on one OS disk | **HIGH** | Neither git nor a verified backup protects it |
| Old VM may hold post-copy changes or data disks | MEDIUM | Not checkable here |
| Backup vault is in a different region from the active VM; protection of `techfest-Main` unverified | MEDIUM | Assumption to verify |
| Container image pinned only by `latest` | MEDIUM | Re-pull may differ |
| Hostname still `techfest` | LOW | Confusing in logs; not a functional problem |

## 6. Recommended next actions
1. Back up this VM's irreplaceable data off-disk before touching any old resource (retirement checklist, step E1).
2. Run the read-only control-plane checks in the retirement checklist (vault items, old-VM activity log, attached disks).
3. Optionally diff a snapshot of the old disk against this disk.
4. Only then decide on deletion.
