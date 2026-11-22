# Multicore CPU Utilisation Analysis

## 1. How the stack uses cores (VERIFIED from per-thread measurements)

| Thread or process | T4 (Phase 2E, pinned) | A10 (3 cores + SMT, unpinned) | Zen 5 (16 cores, CPU rendering) |
|---|---|---|---|
| Gazebo main thread (SimulationRunner + DART step + PreUpdate/Update + ArduPilot waits) | 73–89% of one core at every N | 87.6% / 90.6% / 91.9% at N = 1 / 2 / 4 | 55% (stalled by rendering) |
| Render / sensors thread | 21–37% | ≈ 16% (second busiest) | **83%** |
| llvmpipe rasteriser threads | — | — | 16 × ≈ 10% |
| `arducopter` (per instance) | ≈ 6.5% | 7.6% (N=1), 4.2% (N=4) | 3.2% |
| MAVProxy (per instance) | ≈ 8.5% | — | 3.4% |
| `parameter_bridge` | small | — | 3.9% |
| Host total | ≤ 35% | 32–35% | 22% |
| Gazebo process total | — | 1.48 CPUs (`perf stat`) | 3.2 CPUs |

**Sources:**
- `phase_reports/phase_2E/FLEET_SCALING_REPORT.md` §4;
- the `perf/rtf-investigation` report §1;
- `reports/rtf-root-cause-analysis/evidence/a10_runs.csv` and `zen5_runs.csv`, columns `gz_main_thread_pct`, `gz_top3_threads`, `cpu_total_util_pct`, `gz_process_cpus_utilized`.

## 2. What limits throughput

1. **One serial thread sets the RTF** (VERIFIED). Physics, ECS updates, PreUpdate plugins (including the ArduPilot lock-step receive) and the step loop all run on the Gazebo main thread. It is busy 77–92% of the time and waiting the rest. No other thread is close to saturation on GPU workers.
2. **Physics is not parallel** (VERIFIED):
   - DART 6.13.2 has no threading.
   - gz-physics and gz-sim expose no thread setting.
   - gz-sim 8 runs **PostUpdate** systems in parallel, then waits at a barrier. The heavy work (physics in Update, the lock-step in PreUpdate) is serial.
3. **The host is never CPU-saturated** (VERIFIED): ≤ 35% on GPU workers, and run-queue delay of the main thread 0.1% on T4. Extra cores at the same per-core speed **cannot** raise RTF (Phase 2E conclusion, consistent with the A10's 3 physical cores outperforming the T4's 8).
4. **Per-core speed matters** (VERIFIED by comparison, approximate):
   - T4 → A10 (Zen 2 at about 3.2 GHz → Zen 3 at about 3.7–4.0 GHz): 1.41–1.47× on the 60 s windows;
   - 1.57× on the per-UAV term, 1.18× on the fixed term.
5. **Memory bandwidth and cache contention: UNKNOWN.**
   - IPC and cycle counters are unavailable in these Hyper-V guests (`perf stat`: `cycles <not supported>`). `perf` cannot measure them on Azure VMs of these families.
   - The 12–17% allocator share and the hash-space scan (pointer-chasing over about 830 geoms each step) are cache-sensitive (INFERRED).

## 3. Levers that actually accelerate versus levers that only redistribute

| Lever | Effect on the critical path | Evidence | Label |
|---|---|---|---|
| Pin the main thread to a dedicated **physical** core (no SMT sibling load) | **Accelerates**: fewer migrations, a warm cache, no wake-up on a busy core | +11–15% (Phase 2E O1). Migrations dropped from 7.4k/s (A10, unpinned) to 0 (T4, pinned) | VERIFIED (T4) |
| Give `arducopter` dedicated cores | Redistributes | 0.444 against 0.451–0.461: no gain (`c3bca15`) | VERIFIED |
| Pin the render thread away from the main thread | Avoids interference; gain UNKNOWN on GPU workers | — | INFERRED |
| More vCPUs at the same per-core speed | Redistributes only | Host ≤ 35% | VERIFIED |
| A faster core (clock and IPC) | **Accelerates** every serial stage | T4 → A10 ≈ 1.45× | VERIFIED (approximate) |
| Avoid SMT on the main thread's core | Accelerates when the sibling is busy | The A10 worker had SMT, 3 cores. Effect not separated | UNKNOWN |
| A drop-in allocator (jemalloc, mimalloc) | **Accelerates** the 12–17% allocator share; the arithmetic is unchanged | No measurement | INFERRED (upper bound ≈ 1.1×) |
| Distributed gz-sim (physics split across processes) | Slows down: +0.72 ms synchronisation per 1 ms step; cannot host the UAVSim world | `DISTRIBUTED_PHYSICS_RTF_BENCHMARK.md` | VERIFIED (FAILED) |
| DART 6.20 multithreading | Serial at ≤ 10 UAVs (thresholds of 128 groups or 512 contacts); a physics change | Phase 2E report §2 | VERIFIED (source) |
| Separate simulator instances per UAV | Not one shared forest | — | **Not allowed** |

## 4. Amdahl limits at 10 UAVs

On the T4, airborne: wall time per simulated second = 0.764 + 0.412·N = **4.88 s** at N = 10. The target RTF 0.70 means ≤ 1.43 s, a **3.4×** speed-up.

| Scenario | Achievable speed-up | Label |
|---|---|---|
| Everything except the main thread made free | ≈ 1.0× (it is already not on the critical path) | — |
| Main-thread wait removed entirely (8–23% of its time) | ≤ 1.3× | INFERRED |
| Allocator share made free (≈ 15%) | ≤ 1.18× | INFERRED |
| A per-core speed-up s | ≈ s on compute, less on the wait | — |

Even combined (1.3 × 1.18 × s), reaching 3.4× needs **s ≥ 2.2× the T4's core**, about 1.5× beyond the A10's. Airborne figures are extrapolated (`HISTORICAL_RTF_SCALING.md`).

**On the ground at 10 UAVs**, 8.5× is needed. CPU tuning and hardware alone **cannot** reach that (INFERRED).

## 5. Recommendations (execution-level only, no fidelity impact)

1. Pin the Gazebo main thread to a dedicated physical core; keep its SMT sibling idle.
2. Keep `arducopter`, MAVProxy, the bridges and the render thread on other cores.
3. Prefer **no-SMT** SKUs (T4 v3, Fasv7), or reserve SMT siblings.
4. Measure a drop-in allocator (E4) before relying on it.

For the exact experiments, see `FUTURE_PROFILING_EXPERIMENTS.md`.
