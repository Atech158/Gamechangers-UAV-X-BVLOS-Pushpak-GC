# Root-Cause Analysis: Baseline Ordered-Rotation Strategy on `nominal_edge` and `480112` Latency

**Scope:** SYNTHETIC research simulation results (`GCSEQ` profile, fidelity `F2`, `chain_official_v2` engine/evaluator).
Diagnostic logging added in `reports/revisit_20261202/diagnostics.py` (verified 100% summary parity against `reports/l_shape_opening_20261201/validation_100/results.jsonl` on `GCSEQ:nominal_edge:validation:480100` and `GCSEQ:nominal_official:validation:480112`).

---

## 1. Matched 10-Seed `nominal_edge` Summary (`480100`–`480109`)

- **Timely POIs:** `83 / 100` (`mean = 8.30` per trial)
- **All-10 timely trials:** `1 / 10` (`480100` only)
- **Coverage:** `38,198 / 40,000` cells (`95.495%`) on every trial (`1,802` cells uncovered)
- **Safe recovery:** `10 / 10`, zero safety/connectivity/reserve violations
- **Max detection-to-GCS latency across the 10 edge seeds:** `1.70 s` (on all 83 reported POIs; 1 detected POI was never transmitted)

### Breakdown of the 17 Missed / Late POIs (`480100`–`480109`)

| Root Cause Category | Count | Share | Seeds / POIs |
|---|---:|---:|---|
| **1. In the 4.505% (1,802) never-covered cells** | **11** | **64.7%** | `480101` (1, 3, 5), `480103` (2, 6), `480104` (3, 5, 6), `480107` (5, 6), `480109` (5) |
| **2. Swept before spawn, never revisited after spawn** | **5** | **29.4%** | `480105` (2, 9), `480106` (8), `480107` (1), `480108` (0) |
| **3. Detected, never transmitted (track collision)** | **1** | **5.9%** | `480102` (1) |
| **4. In-footprint after spawn, never detected (occlusion/miss)** | **0** | **0.0%** | — |
| **5. Transmitted, relay/ack latency > 10 s** | **0** | **0.0%** | — |

---

## 2. Detailed Evidence by Root Cause

### Category 1: Never-Covered Cells (11 / 17 on edge-10; 35 / 50 across all 25 edge seeds)
Spatial mapping of the `1,802` uncovered cells in the baseline trajectory (`38,198 / 40,000`):
- **NE corner (`x >= 400, y >= 300`):** `680 / 800` cells (`85%`) uncovered.
- **East strip (`x >= 400, -300 < y < 300`):** `440 / 2,400` cells uncovered.
- **North strip (`-400 < x < 400, y >= 400`):** `293 / 3,200` cells uncovered.
- **Interior (`-400 < x < 400, -400 < y < 400`):** `302 / 25,600` cells uncovered.
- **West edge (`x <= -400`):** `55 / 4,000` cells uncovered (including `480109` POI 5 at `(-482.3, -483.5)` in the SW corner where `95 m`-spaced `l_slots` straddle the `(-470, -475)` bend).
- **SE corner (`x >= 400, y <= -300`):** `0 / 800` uncovered; **South strip (`-400 < x < 400, y <= -400`):** `34 / 3,200` uncovered.

Why the NE corner and East strip stay uncovered:
1. After Rotation 1 (`600.0–1081.0 s`) and `park()` (`1081.0–1194.5 s`), the resumed western-L opening sweep (`1194.5–1475.0 s`) only reaches `y = +147.25 m` before Rotation 2 triggers (`1475.0 s`).
2. Because `sweep_y_m = +147.25 >= 0`, Rotation 2 parks on `parking_side = -1` (south), so the post-Rotation-2 `opposite-corner` phase (`2070.5–2349.0 s`) spends `221.5 s` transferring from south parking `x = -525 m` to `east_slots(-475)` (SE corner) and only sweeps north for `57.0 s` (`2292.0–2349.0 s`) before Rotation 3 interrupts at `2349.0 s`.
3. After Rotation 3 (`2349.0–2821.0 s`) and `park()` (`2821.0–2934.5 s`), UAV 0 already spent `~555 s` airborne since its Rotation-3 relaunch (`~2379 s`), leaving only `~380 s` above reserve (`359 s` at `3210 s`). `select_pass()` only evaluates `~105 m` sub-intervals (`starts = -475, -370, ..., 475`), each incurring a `~200+ s` transfer from `x = -525 m`. Thus only a single `east edge` segment executes (`2934.5–3210.0 s`) before `margin()` hits `0`, leaving NE (`x >= 400, y >= 300`) and half the east strip unscanned.

### Category 2: Swept Before Spawn, Never Revisited After Spawn (5 / 17 on edge-10; 13 / 50 across all 25 edge seeds)
All 5 POIs were covered during the resumed opening sweep (`1381.5–1447.0 s`) and spawned shortly after (`1537.4–1814.8 s`):
- `480105` POI 2: `(144.5, 456.2)`, `cell_last_seen = 1381.5 s`, `spawn_t = 1537.4 s`
- `480105` POI 9: `(219.1, 263.5)`, `cell_last_seen = 1447.0 s`, `spawn_t = 1813.3 s`
- `480106` POI 8: `(111.2, 458.6)`, `cell_last_seen = 1384.0 s`, `spawn_t = 1814.8 s`
- `480107` POI 1: `(-315.8, 444.2)`, `cell_last_seen = 1387.0 s`, `spawn_t = 1774.5 s`
- `480108` POI 0: `(101.9, 453.1)`, `cell_last_seen = 1385.5 s`, `spawn_t = 1780.1 s`

Four of the five lie along the north edge (`y in [444.2, 458.6]`), which is swept once around `t ~ 1385 s` and never revisited because: (a) the post-Rotation-2 east pass runs south-to-north and stalls before reaching north, and (b) post-Rotation-3 `select_pass` gives absolute priority to `unknown > 0` cells on a single `east edge` segment before battery margin expires.

### Category 3: Track-Association Report Suppression (1 / 17 on edge-10: `480102` POI 1)
- `480102` POI 1 (`survivor`, `(470.7, -466.1)`, `spawn = 0.0`) was observed at `2281.0 s` and detected at `2281.5 s`, but `tx = None`, `rx = None`.
- POI 0 (`survivor`, `(466.3, -482.7)`, `spawn = 1825.3`) lies **17.2 m away** and was detected at `2280.0 s`, creating a `Track` at `(462.75, -486.99)` with `rep_det = True`.
- `ModularStrategy._poi()` merges any same-category detection within `25.0 m` (`dist = 22.35 m < 25.0 m`) into the existing track and skips `_report()` because `tr.rep_det` is already `True`.

---

## 3. Root Cause of the `49.1 s` Max Detection-to-GCS Latency (`validation_100`)

- **Trial & Event:** `GCSEQ:nominal_official:validation:480112`, POI 8 (`signal_fire` at `(-437.86, -35.74)`, `spawn_t = 1093.4 s`).
- **Observed Timestamps (`official_480112_diag.json`):**
  - `poi_first_obs[8] = 2205.0 s`
  - `poi_detect[8] = 2205.5 s` (`n_pending_msgs = 0`)
  - `poi_tx[8] = 2254.0 s` (strategy finally creates a report **48.5 s later**)
  - `poi_rx[8] = 2254.6 s`, `poi_ack[8] = 2254.7 s` (`tx -> rx = 0.60 s` over a 12-hop chain)
  - Total `det_to_rx = 49.10 s` (`> 10 s` deadline).
- **Why:** POI 9 (also `signal_fire`, at `(-452.81, -23.65)`, **19.2 m away**) spawned at `0.0 s`, was detected at `81.0 s`, and created a track (`rep_det = True`, `n = 108` observations by `2205.5 s`, centroid `(-452.97, -23.22)`). At `2205.5 s`, POI 8's detection fell `19.63 m < 25.0 m` from Track 9's centroid, so `ModularStrategy._poi()` absorbed it into Track 9 without reporting. Only at `2254.0 s`—when a noisy detection sample landed `> 25.0 m` from Track 9's centroid—did `_poi()` instantiate a new track and transmit.
- **Conclusion:** **Not** a radio topology gap, rotation hop gap, or ack-logic failure; relay latency itself was `0.60 s`. The `48.5 s` stall occurred inside `ModularStrategy._poi()` before transmission.
