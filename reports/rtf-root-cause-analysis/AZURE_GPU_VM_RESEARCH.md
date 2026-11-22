# Azure GPU VM Research

**Sources:**
- Microsoft Learn size pages, fetched 2026-11-22:
  - NVadsA10 v5: https://learn.microsoft.com/azure/virtual-machines/sizes/gpu-accelerated/nvadsa10v5-series
  - NVads V710 v5: https://learn.microsoft.com/azure/virtual-machines/sizes/gpu-accelerated/nvadsv710-v5-series
  - NC RTX PRO 6000 BSE v6: https://learn.microsoft.com/azure/virtual-machines/sizes/gpu-accelerated/nc-rtxpro6000-bse-v6-series
  - Fasv7: https://learn.microsoft.com/azure/virtual-machines/sizes/compute-optimized/fasv7-series
  - AMD Linux driver guide: https://learn.microsoft.com/azure/virtual-machines/linux/azure-n-series-amd-gpu-driver-linux-installation-guide
- **Prices:** the public Azure Retail Prices API, Linux, fetched 2026-11-22 (`evidence/azure_prices_20261122.txt`). These are list prices; **Spot prices change**, and a price meter does **not** prove quota or capacity.
- **Subscription-specific availability and quota: UNKNOWN.** No Azure credentials were used.

## 1. What the hardware must fix (from the root-cause analysis)

1. **A faster single core** for the serial Gazebo main thread. This is the dominant lever.
2. **A real GPU with Linux EGL** for ogre2 camera rendering. CPU rendering starves the cameras (VERIFIED). Any modern GPU slice is enough at ≤ 4 cameras: the A10 1/6 was 2% busy.
3. **Few, fast, non-SMT cores** are better than many slow ones. About 6–8 physical cores cover the main thread, render thread, 10 × `arducopter`, MAVProxy and bridges. The host stayed ≤ 35% busy.

## 2. Candidates

| SKU | CPU (published) | vCPU / SMT | GPU (partition) | RAM | Linux graphics | Spot $/h (region) | PAYG $/h |
|---|---|---|---|---|---|---|---|
| `Standard_NC8as_T4_v3` (old baseline) | EPYC 7V12, Zen 2, ≈ 3.3 GHz boost | 8 / **no SMT** (VERIFIED `lscpu`) | T4, full, 16 GB | 56 GiB | NVIDIA CUDA/GRID; EGL VERIFIED | 0.258 (Central India) | 0.827 |
| `Standard_NV6ads_A10_v5` (post-resize, measured) | EPYC 74F3V, Zen 3, 3.2 base / **4.0 all-core** | 6 / **SMT** (VERIFIED: 3 cores × 2) | A10 1/6, 4 GB | 55 GiB | **GRID 595.91.07 + EGL VERIFIED** (`A10-4Q`) | 0.118 (CI) | 0.636 |
| `Standard_NV12ads_A10_v5` | same | 12 / SMT (INFERRED from NV6) | A10 1/3, 8 GB | 110 GiB | as above | **0.235** (CI) | 1.271 |
| `Standard_NV36ads_A10_v5` | same | 36 / SMT | A10 full, 24 GB | 440 GiB | as above | 0.828 (CI) | 4.48 |
| `Standard_NV12ads_V710_v5` | **EPYC 9V64F, Zen 4 (Genoa "F"), 3.95 base / 4.3 all-core** | 12 / SMT ("dedicated vCPU threads") | AMD Radeon PRO V710 1/2, 12 GB | 64 GiB | AMD driver for Ubuntu 22.04/24.04 (amdgpu-dkms, ROCm, Vulkan). **OpenGL/EGL not stated**; our container uses its own Mesa 23.2 (radeonsi). **UNVERIFIED** | 0.185 (East US); 0.240 (West Europe) — **no price meter in Central India** | 1.00 (East US) |
| `Standard_NV24ads_V710_v5` | same | 24 / SMT | V710 full, 24 GB | 128 GiB | as above | 0.370 (East US) | 2.00 |
| `Standard_NC24lds_xl_RTXPRO6000BSE_v6` | **Intel Xeon 6 Granite Rapids-AP, all-core turbo up to 4.2 GHz** | 24 / SMT | RTX PRO 6000 Blackwell SE 1/4, 24 GB | 72 GiB | Driver not stated on the size page (vGPU partition; GRID-type driver INFERRED). EGL UNVERIFIED | 0.292 (CI); 0.230 (West US 2) | 1.582 (CI) |
| `Standard_NC36ds_xl_RTXPRO6000BSE_v6` | same | 36 / SMT | 1/4, 24 GB | 132 GiB | same | 0.373 (CI) | 2.019 |
| `Standard_F16as_v7` (Zen 5, measured) | EPYC 9005 Turin ("9V45" in `lscpu`), up to **4.5 GHz** | 16 / **no SMT** | **none** | 64 GiB | llvmpipe only: cameras starved (VERIFIED) | 0.130 (CI) | 0.706 |

## 3. Per-core expectations (INFERRED from published clocks and vendor IPC claims; no measurement except the A10)

| CPU | Clock under all-core load | Estimated single-thread speed versus 74F3V | Evidence |
|---|---|---|---|
| EPYC 7V12 (T4) | ≈ 3.2–3.3 GHz | ≈ 0.69× (measured inverse: T4 → A10 gave ≈ 1.45×) | VERIFIED (approximate) |
| EPYC 74F3V (A10) | 4.0 all-core (3.7–3.8 reported in `/proc/cpuinfo`) | 1.0× | baseline |
| Xeon 6 GNR-AP (RTX PRO BSE v6) | up to 4.2 | ≈ 1.05–1.2× | vendor clock only |
| EPYC 9V64F (V710) | **4.3 all-core** | ≈ 1.15–1.25× (clock 1.075× × Zen 4 IPC gain claimed by AMD ≈ 1.13×) | INFERRED |
| EPYC 9005 / 9V45 (Fasv7) | up to 4.5 (4.36 mean reported) | ≈ 1.3× | INFERRED; **no GPU** |

**vCPU caveats:**
- On SMT sizes a vCPU is a hyperthread. A busy sibling slows the main thread; pin it and leave its sibling idle.
- Hyper-V hides frequency and steal: there is no `cpufreq` and no steal clock. "All-core peak" figures are the provider's and are not verifiable from inside the guest.
- Spot host placement varies ±9% (VERIFIED earlier).

## 4. Desktop reference (i9 / Ryzen 9 9000-class)

**Reference:** the organizers' reported 16-core desktop. Its source is **not in our repositories** (REPORTED by the user only).

**Single-thread:** a Ryzen 9 9950X (Zen 5, up to 5.7 GHz boost) or a recent i9 (up to about 6 GHz) runs a single hot thread at 5+ GHz on bare metal. That is about 1.4× the 74F3V's clock, plus Zen 5 IPC. A plausible **1.6–1.9× per-core advantage over the A10 worker** (INFERRED from vendor data), with no hypervisor, no SMT-sibling neighbours and a full desktop GPU for EGL.

**Implication:** the organizers' numbers may be unreachable on any Azure VM. **A dedicated desktop-class host is the best performance reference** and probably the fastest single option. Not measured; a measurement on such a machine (E9) would calibrate every estimate here.

## 5. Ranking for our bottlenecks

| Rank | SKU | Why | Main risk |
|---|---|---|---|
| 1 | **`Standard_NV12ads_V710_v5`** | Highest published all-core clock among GPU VMs (4.3 GHz Zen 4); a GPU for rendering; cheapest Spot of the fast options (≈ $0.185 East US) | **AMD GPU:** OpenGL/EGL for ogre2 inside the organizer's container (Mesa radeonsi on an SR-IOV VF) is unverified; NVIDIA-specific scripts change; not offered in Central India (latency is irrelevant for batch simulation) |
| 2 | **`Standard_NC24lds_xl_RTXPRO6000BSE_v6`** | Xeon 6 at up to 4.2 GHz all-core; NVIDIA, so the same EGL path as the A10; offered in Central India (≈ $0.29 Spot) | vGPU driver path and EGL on this new series unverified; 24 vCPU with SMT |
| 3 | `Standard_NV12ads_A10_v5` | Known working (GRID + EGL VERIFIED on NV6); 1/3 GPU; 6 physical cores, so the main thread can have a clean core (NV6 had only 3) | Per-core speed equals the NV6 already measured: **1-UAV ground ≈ 0.74, 4-UAV ≈ 0.28** |
| — | `Standard_F16as_v7` and other CPU-only SKUs | Fastest Azure core, but no GPU | Cameras starve: **unusable at full fidelity** (VERIFIED) |

**Will any VM reach 10 UAVs at RTF ≥ 0.70? No** (INFERRED). The best published Azure per-core gain over the A10 is about 1.2–1.3×. The target needs 2.35× beyond the A10 in the air and 5.5× on the ground (`HISTORICAL_RTF_SCALING.md` §3). Hardware narrows the gap; it does not close it.
