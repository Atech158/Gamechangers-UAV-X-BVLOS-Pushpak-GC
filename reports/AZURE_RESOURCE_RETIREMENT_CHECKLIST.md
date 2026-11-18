# Azure Resource Retirement Checklist

| | |
|---|---|
| Audit date | 2026-11-18 (UTC) |
| Audited from | `techfest-Main` (Central India, Standard_D16as_v5, OS disk `Techfest`), read-only. Identity from Azure IMDS |
| Scope | Decide whether `techfest`, its OS disk, `pushpak-spot` and `techfest-backup-vault` can be retired. **No Azure operation was executed.** The Azure control plane (portal or CLI) was not queried |

**Overall verdict: NOT READY TO RETIRE.** Every check that concerns the old VM, the backup vault or the worker is UNKNOWN or FAIL. The reason in each case is that it can only be decided by inspecting those resources, which this VM cannot do. Passing tests on this VM do not show that the migration is complete.

**Result codes:**
- **PASS:** verified with evidence.
- **FAIL:** verified to be unmet.
- **UNKNOWN:** not verifiable from here.

## A. Old-VM data preservation (`techfest`, OS disk `techfest_OsDisk_1_6e3d9256db9741578b7370a7d71a8625`)

| # | Check | Result | Evidence / reason |
|---|---|---|---|
| A1 | The active OS disk descends from the old VM's disk | **PASS (strong local evidence)**: the old VM's identity is still UNKNOWN | The journal on this disk holds 63 boots from **2026-08-31 18:12** onwards. cloud-init has two instance records: `8c193b0d…` (created 2026-08-31 18:12, last used 2026-11-01) and `69f23d1d…` (created **2026-11-01 18:32**), which is this VM's `vmId`. Boot −25 (2026-11-01 09:38) shows 4 vCPU and 16 GB; boot −24 (18:32 the same day) shows 16 vCPU and 64 GB. So this disk was moved from a 4 vCPU/16 GB VM to `techfest-Main` on 2026-11-01. That the earlier VM is the one named `techfest` is consistent but **not proven**: no VM name or region for instance `8c193b0d` survives locally |
| A2 | Nothing was created or changed on the old VM after the copy | **UNKNOWN** | The last old-instance boot recorded here ended 2026-11-01 10:08 UTC. Any later boot of `techfest` would not appear on this disk. Check the activity log or boot diagnostics of `techfest` for starts after 2026-11-01 10:08 UTC |
| A3 | No unique files on the old OS disk | **UNKNOWN (BLOCKED)** | Not inspected. Needs either (a) attaching a snapshot of the old disk read-only to a VM and diffing it against this disk (`rsync -n -c` or a `sha256` manifest of `/home`, `/etc`, `/opt`, `/var/lib/docker` volumes), or (b) a complete filesystem inventory of it |
| A4 | No data disks or other storage attached to the old VM | **UNKNOWN** | Check the VM's storage blade or `az vm show` in the control plane. This VM has no data disks (IMDS) |
| A5 | Old VM not referenced by code or config | **PASS** | No reference to another host, region or `cloudapp.net` in the repository's text files |
| A6 | Snapshot of the old OS disk retained before deletion | **UNKNOWN** | Recommended: take one and keep it for an agreed period (e.g. 30 days) before deleting the disk |

## B. Active-VM integrity (`techfest-Main`)

| # | Check | Result | Evidence |
|---|---|---|---|
| B1 | VM identity is as expected | **PASS** | IMDS: name `techfest-Main`, CentralIndia, OS disk `Techfest`, 128 GB Premium_LRS. Guest hostname is still `techfest` (inherited from the disk) |
| B2 | Repository present, with HEAD and branch as documented | **PASS** | `run-env` @ `5378402`. Matches the handoff |
| B3 | Source matches the last recorded engineering state | **PASS** | `SHA256SUMS_after_2F_1c_E` 10/10 OK and `SHA256SUMS_after_runbook_rev5` 5/5 OK |
| B4 | Offline regression suite reproduces | See `CURRENT_CODEBASE_HEALTH_AUDIT.md` §3 | — |
| B5 | Evidence referenced by the handoff documents exists | **PASS** | All 226 path references resolve. No evidence file listed by any manifest is missing |
| B6 | Work protected against loss of this single disk | **FAIL** | Only 19 of 119 `src/uavx` Python files are tracked by Git. All of `phase_reports/` is untracked. Nothing has been pushed since 2026-08-31. `~/uavx-dataset-generator` (human labels) is not under version control. No backup of this VM was verified (C2) |
| B7 | Simulator assets present to resume live work | **PASS (presence)** | Image `meity-uav-challenge` (18 GB) and UAVSim workspace present. Container stopped; not started in this audit |
| B8 | SSH access to the worker preserved | **PASS (presence only)** | `~/.ssh/config` has `Host pushpak-spot`. Key files exist but were not read; connectivity not tested |

## C. Backup retention (`techfest-backup-vault`, South Central India)

| # | Check | Result | Reason |
|---|---|---|---|
| C1 | Which VMs the vault protects, and its recovery points | **UNKNOWN** | Control plane not queried. Run `az backup item list` / `az backup recoverypoint list` (read-only) |
| C2 | `techfest-Main` is backed up | **UNKNOWN; probably not by this vault** | A Recovery Services vault normally protects VMs in its own region. The vault is in South Central India and this VM is in Central India. **Assumption to verify** |
| C3 | The vault holds the only restorable copy of the old VM | **UNKNOWN** | If the old disk is deleted, the vault's recovery points may become the only copy. Check retention before deleting either |
| C4 | Soft delete and legal holds are understood | **UNKNOWN** | Deleting a vault requires stopping protection and deleting backup data. Soft-deleted items are kept for 14 days by default. Confirm the settings |
| C5 | Recovery requirement agreed with the team (how long old data must remain restorable) | **UNKNOWN** | Team decision |

## D. Dependencies

| # | Check | Result | Reason |
|---|---|---|---|
| D1 | `techfest-Main` does not depend on the old VM's network, disk or IP | **PASS (locally)** | No reference in code or config. The Azure network topology (VNet, NSG, peering, public IP) was not inspected: UNKNOWN in the control plane |
| D2 | `pushpak-spot` holds nothing unique | **UNKNOWN** | Phase 2E REPORTED that worker evidence was copied back and hash-checked (`phase_reports/phase_2E/evidence/gpu_benchmark/worker_run_archives/`). Worker-only items reported earlier: `~/gpu_worker/` (source copy), `~/dartmt/` (DART clones), and its prepared container and driver setup (scripts kept locally under `gpu_benchmark/scripts/`) |
| D3 | `pushpak-spot` is still needed | **UNKNOWN (team decision)** | The roadmap plans live 2-UAV runs on the worker (RTF 0.63 against about 0.05–0.07 for 2 UAVs on this VM). Retiring it removes the only GPU environment |
| D4 | Container image can be re-pulled | **UNKNOWN** | Tag `latest`; digest not recorded |
| D5 | Shared resources (resource groups, VNets, disks, snapshots, public IPs, NICs, storage accounts) used by several VMs | **UNKNOWN** | IMDS shows `techfest-Main` is in resource group `Techfest`. The old VM's resource group is not known locally. Deleting a resource group deletes everything in it |
| D6 | Cost-only resources left after a VM delete (orphan NICs, public IPs, disks) | **UNKNOWN** | List them in the control plane after any deletion |

## E. Order of operations (proposed; nothing executed)
1. Copy the irreplaceable data off this VM: the uncommitted repository tree, `~/uavx-dataset-generator` and `~/.ssh` (securely). With authorisation, push to a branch or take a snapshot of `Techfest`.
2. Query the backup vault read-only (C1–C4) and record the recovery points.
3. Snapshot `techfest_OsDisk_1_…`. Attach it read-only to a VM and diff it against this disk (A3). Check the activity log for starts of `techfest` after 2026-11-01 10:08 UTC (A2).
4. Delete the `techfest` VM only after steps 1–3 pass. Keep the snapshot for the agreed period.
5. Decide on `pushpak-spot` separately (D2–D3).
6. Retire the vault last, after its recovery points are no longer required (C5).
