# AI Integration Interface Contract: Five-Class Rescue-Object Detector

| | |
|---|---|
| Date | 2026-11-18 |
| Status | **DESIGN ONLY: PLANNED.** Nothing in this contract is implemented. The Stage 0 backup gate failed (`AI_INTEGRATION_BACKUP_GATE.md`), so no mission code was changed |
| Sources inspected | `~/uavx-dataset-generator/reports/M000_*.md`, `M001_TRAINING_AND_COMPARISON.md`, `training/runs/*/args.yaml`, `datasets/uavx_yolo/*/data.yaml`, `CLAUDE.md`; mission code in `src/uavx/perception/`, `reporting/`, `planner/target_registry.py`, `reporting_contract.py`, `swarm_orchestrator.py`; official `~/meity_grand_challenge/uavsim/uavsim/world.py` and `docs/MANUAL.md` |
| Model execution | **None.** No weights were loaded and no inference was run. Weights were hashed only |

**Labels:**
- **VERIFIED:** inspected today.
- **REPORTED:** stated in AI-01 or earlier reports.
- **PLANNED:** proposed design.
- **BLOCKED.**
- **UNKNOWN.**

---

## 1. Model deliverables (Stage 1)

### 1.1 Candidates

| | M000 (named in the brief) | **M001** (AI-01's recommended candidate, trained today 09:17–09:32 UTC) |
|---|---|---|
| Weights | `~/uavx-dataset-generator/training/runs/m000_baseline/weights/best.pt` | `~/uavx-dataset-generator/training/runs/m001_targeted/weights/best.pt` |
| sha256 (VERIFIED today) | `96f60795e7555bacfce361874e88bd90ca643644fe7b3279af3d49940075f338` | `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586` |
| `last.pt` sha256 | `26b026d8…7427265` (same tensors; only the zip root folder differs, REPORTED) | `082f94f9…3642ab86` |
| Size / permissions | 5,501,082 B / read-only | 5,501,082 B / read-only |
| Run manifest | `training/runs/m000_baseline/SHA256SUMS`: 9/9 OK (VERIFIED; log entries resolve under `training/logs/`) | `training/runs/m001_targeted/SHA256SUMS` (present) |
| Training data | v002: 58 images | v003: 78 images (v002 + 20 targeted Batch04) |
| Architecture | YOLO11n, 2,605,855 parameters, fp16 weights in the checkpoint (REPORTED, AI-01 integrity report) | Same |
| Training settings | imgsz 640, batch 16, 100 epochs, AdamW, seed 0, `val=False`, CPU (VERIFIED in `args.yaml`) | Same, except `data` and `name` (REPORTED; `imgsz: 640` VERIFIED) |

**Which model to integrate is a user decision.** The adapter does not depend on it: the model is chosen by path plus an allow-listed sha256.

### 1.2 Classes (VERIFIED: `datasets/uavx_yolo/v002/data.yaml`, `val_b03_v001/data.yaml`)

| Model id | Model label | UAVSim site type (MANUAL §1, `world.py`) | Brief wording | Canonical mission label (PLANNED) |
|---:|---|---|---|---|
| 0 | `survivor` | survivor | survivor | `survivor` |
| 1 | `wreckage` | aircraft wreckage / `wreckage` | wreckage | `wreckage` |
| 2 | `tent` | tent | tent | `tent` |
| 3 | `supply_crate` | supply crate / `crate` | supply crate | `supply_crate` |
| 4 | `signal_fire` | signal fire / `signal_fire` | bonfire / signal fire | `signal_fire` |

The adapter must fail closed if the checkpoint's embedded `names` differ from this table. That check happens at load time and has not been done yet (BLOCKED: it needs the model to be loaded).

### 1.3 Input, preprocessing, output (REPORTED or UNKNOWN until a model run is approved)

| Item | Value | Status |
|---|---|---|
| Source frames | 640×480, from `/<drone>/gimbal_cam/image_raw`, decoded by `decode_frame()` to **BGR** uint8 | VERIFIED (code) |
| Training images | 640×480 renders loaded by Ultralytics (OpenCV, BGR) | REPORTED (AI-01 validation: 640×480) |
| Model input | Ultralytics `predict` letterboxes to stride-32 at `imgsz=640`, converts BGR→RGB, scales to 0–1 and lays out NCHW. Feed the BGR array directly | REPORTED (Ultralytics convention). **Must be confirmed in the approved model test** |
| Raw head output | `(1, 4+5, N)` = `(1, 9, N)`: box xywh in the letterboxed input and 5 class scores, with no objectness. N = 8,400 for 640×640 | REPORTED (YOLO11 detect convention); UNKNOWN for this checkpoint until run |
| After NMS (Ultralytics) | Per box: `xyxy` (original image px), `conf`, `cls` | REPORTED |
| Confidence / NMS | Evaluations used conf 0.25 and NMS IoU 0.7 for deployment analysis, and conf 0.001 for mAP. `max_det` 300. NMS is class-aware (`agnostic_nms: false`) | VERIFIED in `args.yaml` and AI-01 reports (settings); thresholds are library defaults, not tuned |

### 1.4 Validation evidence: offline, simulator-rendered, not in flight (REPORTED by AI-01)

Fixed val set `val_b03_v001`: 39 images, 47 objects, seeds 1011–1013. VERIFIED: 39 images present, `eval_results.json` present.

| Metric | M000 | M001 |
|---|---:|---:|
| Precision / Recall | 0.922 / 0.871 | 0.948 / 0.899 |
| mAP50 / mAP50-95 | 0.921 / 0.497 | 0.961 / 0.547 |
| Deploy TP / FP / FN (conf 0.25, IoU 0.5) | 38 / 5 / 9 | 42 / 6 / 5 |

Per class, M001 at the deployment threshold (TP/FP/FN):

| Class | TP / FP / FN |
|---|---|
| survivor | 5 / 3 / 0 (duplicate second boxes) |
| wreckage | 11 / 1 / 3 |
| tent | 10 / 2 / 1 |
| supply_crate | 7 / 0 / 1 |
| signal_fire | 9 / 0 / 0 |

**These numbers are not in-flight performance.** AI-01 lists the known limitations:
- the sample is small (5 survivors);
- renderer, assets and seeds are all the same as in training;
- the remaining misses are far-field objects of ≤ 9 px in oblique views;
- M001 adds duplicate survivor boxes;
- test seeds 1014–1016 have never been rendered or evaluated;
- frames from moving flight (blur, gimbal motion, altitudes 15–25 m) are untested.

### 1.5 Runtime requirements

| Item | Value | Status |
|---|---|---|
| Libraries | torch 2.15.0+cpu, torchvision 0.29.2+cpu, ultralytics 8.4.212, numpy 2.5.4, opencv-python 5.0.0.93, Python 3.14.4 (`.venv-yolo`, `reports/backup_manifest_20261118/pip_freeze_venv-yolo.txt`) | VERIFIED (pip freeze) |
| Mission env `~/uavx-env` | **None of torch, ultralytics or onnxruntime is installed**. numpy 2.5.2, OpenCV 5.0.0 | VERIFIED |
| CPU / GPU | Trained and evaluated CPU-only (AMD EPYC 7763). The T4 worker has never run the model | VERIFIED (CPU) / UNKNOWN (GPU) |
| CPU latency | 14.8–21.7 ms/image at 640 (Ultralytics timing, batch eval, not the mission host under load) | REPORTED |
| Memory | Training peak RSS about 5 GB. **Inference memory is UNKNOWN** (estimate: a few hundred MB, mostly torch). Measure in the approved model test | UNKNOWN |

---

## 2. Mission integration points (Stage 2, VERIFIED by code reading)

```
UAVSim container: uavsim_camera_bridge.py (rclpy) --TCP--> FrameReceiver (perception/camera_source.py, background thread)
  swarm_orchestrator._reporting_loop (asyncio, every 0.05 s)  <-- SAME EVENT LOOP AS FLIGHT SAFETY TICKS
    _reporting_tick(): poses -> DetectionReportingService.update_pose; FrameReceiver.drain(); FleetCameraRouter.route()
      DetectionReportingService.process_frame(RawCameraFrame)          (reporting/service.py)
        CameraPipeline.process(): decode_frame -> BGR; CameraObservation(observation_id=OBS_<uav>_<seq>, image_sha256)
           pose lookup by SimClockTracker (frame stamp -> autopilot time) + PoseHistory
           ArUcoDetector.detect_markers(gray) -> _on_marker -> project_pixel_to_ground -> TargetDetection (confirm 2 frames)
        _handle_detection: TargetRegistry.add_detection; EvidenceStore.save(JPEG+sidecar, sha256); ReportLink.submit
        CoverageGrid.mark_footprint
      DetectionReportingService.tick(): link -> GcsReportReceiver (in-process), receipts -> registry reporting state
```

**Finding (design-critical):**
- `_reporting_tick` runs **synchronously on the orchestrator's asyncio loop**, the same loop that runs the 0.5 s safety tick (Phase 2F-1c-B/D). ArUco detection is cheap.
- YOLO at about 15–22 ms per frame per vehicle on CPU, plus torch thread contention with Gazebo, **must not run on that loop**.
- Exceptions in `_reporting_tick` are caught and counted ("flight is unaffected"). A slow call is not caught: it blocks the loop.

**Attachment point (PLANNED):**
- The object detector attaches **inside `DetectionReportingService.process_frame`**, alongside `CameraPipeline`. It shares the same decoded BGR frame, `CameraObservation` (id, stamp, image hash), pose and clock.
- It never touches the ArUco path, `TargetDetection` or the marker report timing.
- Inference is submitted to a worker. Results come back on a later tick and are matched by `observation_id`.

---

## 3. Detector adapter interface (Stage 3, PLANNED)

**New package:** `src/uavx/perception/objects/`. No module-level model import: torch and ultralytics are imported only inside `initialize()` of the real backend.

```python
# uavx/perception/objects/schema.py
class RescueClass(IntEnum): SURVIVOR=0; WRECKAGE=1; TENT=2; SUPPLY_CRATE=3; SIGNAL_FIRE=4
CLASS_NAMES = {0:"survivor",1:"wreckage",2:"tent",3:"supply_crate",4:"signal_fire"}

@dataclass(frozen=True)
class ModelIdentity:
    model_id: str            # e.g. "M001"
    weights_sha256: str      # must be in the configured allow-list
    class_names: Mapping[int, str]
    imgsz: int
    backend: str             # "mock" | "ultralytics-cpu" | "ultralytics-cuda" | "onnxruntime-cpu" (later)

@dataclass(frozen=True)
class FrameRef:              # identity of the source image, never the pixels
    observation_id: str      # CameraObservation.observation_id  (OBS_<uav>_<seq>)
    uav_id: str; camera_topic: str; frame_seq: int
    stamp_s: float           # image header stamp, ClockSource.WORLD_SIM
    image_sha256: str; width: int; height: int

@dataclass(frozen=True)
class ObjectBox:
    class_id: int; class_name: str; confidence: float
    xyxy_px: Tuple[float, float, float, float]   # original 640x480 frame pixels
    box_index: int

@dataclass(frozen=True)
class ObjectDetectionResult:
    frame: FrameRef; model: ModelIdentity
    status: str              # OK | EMPTY | REJECTED_FRAME | TIMEOUT | DROPPED | ERROR
    boxes: Tuple[ObjectBox, ...]
    inference_ms: Optional[float]; error: Optional[str]
    conf_threshold: float; nms_iou: float

class ObjectDetectorError(Exception): code: str   # MODEL_NOT_FOUND, CHECKSUM_MISMATCH, CLASS_MAP_MISMATCH,
                                                  # BACKEND_UNAVAILABLE, NOT_INITIALIZED, INFERENCE_FAILED

class ObjectDetector(Protocol):
    def initialize(self) -> ModelIdentity: ...    # explicit; verifies sha256 + class map; raises ObjectDetectorError
    def detect(self, image_bgr: np.ndarray, frame: FrameRef) -> ObjectDetectionResult: ...   # never raises
    def shutdown(self) -> None: ...               # idempotent
    @property
    def health(self) -> DetectorHealth: ...       # UNINITIALIZED | READY | DEGRADED | FAILED | STOPPED
```

**Implementations:**
- **`MockObjectDetector`:** scripted boxes per `observation_id` or `frame_seq`, configurable latency and errors. For tests and simulator dry runs.
- **`UltralyticsObjectDetector`:** lazy import. `device` is `"cpu"` or `"cuda:0"`. `torch.set_num_threads(n)` is configurable, default 2. It checks the sha256 before loading. It verifies `model.names` equals `CLASS_NAMES` exactly.
- **`OnnxObjectDetector`:** later, only if AI-01 exports ONNX.

**Off-loop execution: `AsyncObjectDetectionWorker`.**
- One worker thread (or, if decided, a sidecar process).
- A per-vehicle bounded queue of size 1: the newest frame wins, and replaced frames are counted as `DROPPED`.
- `submit()` is non-blocking.
- `drain_results()` is called from the reporting tick.
- A per-frame timeout produces `TIMEOUT`.
- K consecutive errors set health to `FAILED`. The service then continues **ArUco-only** and logs one alert.
- `shutdown()` joins the worker with a timeout.

**Configuration** (PLANNED, `PerceptionConfig`; all defaults off):
- `object_detection_enabled: false`
- `object_model_path`
- `object_model_sha256_allowlist: [...]`
- `object_conf_threshold: 0.25`
- `object_nms_iou: 0.7`
- `object_device: cpu`
- `object_threads: 2`
- `object_frame_stride: 1`
- `object_timeout_s: 1.0`

There are no hard-coded paths. The model path must point to a copy of the weights inside the mission's own artefact directory, not into the AI-01 workspace.

**Fair-play boundary:** AI-01's `CLAUDE.md` permits only weights, images and labels to cross into the competition stack. No AI-01 seeds, ground truth, manifests or code may be imported or referenced.

---

## 4. Marker–object association (Stage 4, PLANNED)

### 4.1 Facts the design rests on

| Fact | Source | Status |
|---|---|---|
| Each site has one prop of one class and one 3 m ArUco plate "beside" it | MANUAL §1 | VERIFIED (document) |
| The plate centre sits along the prop's heading, by class: survivor 3.2 m, wreckage 5.9 m, tent 5.4 m, crate 3.6 m, signal_fire 5.1 m | `world.py` `marker_offset_m()` and `PROP_FOOTPRINTS` (computed today) | VERIFIED (official source, current workspace `d42d39e`). **Assumes the final run uses the same generator** |
| Prop footprint radius from the prop origin: survivor 0.97, wreckage 3.8, tent 2.7, crate 4.0, fire 2.5 m | same | VERIFIED (source) |
| Minimum distance 15 m between props, and between plates | `world.py` `ROI_MIN_SEPARATION_M` | VERIFIED (source) |
| Marker absolute localisation error in flight: 0.16, 2.38 and 11.93 m (n = 3, S3) | `phase_reports/phase_2E/evidence/live/S3/08_score.txt` | VERIFIED (evidence) |
| Ground projection: `project_pixel_to_ground` (pinhole, 2.0 rad HFOV, yaw plus gimbal quaternion, flat ground) | `camera_pipeline.py` | VERIFIED (code) |

### 4.2 Rules
1. **Object ground point.** Use the projection of the box centre. For oblique views (off-nadir > 3°) also project the bottom-centre, and record both. Uncertainty σ grows with:
   - height;
   - off-nadir angle;
   - pose age;
   - unsteady pose;
   - the box's pixel size (a 6 px box has about 1 px or more centre error).

   No calibrated σ exists yet (UNKNOWN). Start from an explicitly configured model and log every input so it can be calibrated from flight data.
2. **Two evidence strengths. "Same image" alone is never an association.**
   - **Same-frame geometry (strong):** the marker corners and the object box come from the same frame and pose. Their *relative* ground vector cancels most of the vehicle-position error. Accept only if the relative distance fits the class's expected offset (3.2–5.9 m from plate centre to prop origin, plus the footprint extent and σ_rel), with a tolerance set in configuration.
   - **Cross-frame absolute positions (weak):** used only when the marker and object were never seen together. Requires both absolute estimates within the gate. Absolute errors of up to about 12 m have been seen, against a 15 m site separation, so these associations are usually reported as `AMBIGUOUS`.
3. **Neighbour test.** An association is `ASSOCIATED` only if the next-nearest marker hypothesis is clearly worse: a ratio or margin, configured. Otherwise it is `AMBIGUOUS`, with all candidates listed.
4. **Accumulation across frames.** Keep a per-marker class tally (sum of confidences, number of distinct frames, number of same-frame confirmations).
   - **Promote to `CONFIRMED_ASSOCIATION`** after at least N distinct frames, at least 2 of them same-frame geometric confirmations (N configurable, proposed 3), and a winning class margin.
   - **One prop class per site.** Two classes both near threshold produce `CLASS_CONFLICT`. It is reported with evidence and never silently resolved. This guards against the M000/M001 survivor↔fire and duplicate-box confusions.
5. **Duplicates.**
   - **Within a frame:** class-aware NMS (from the model), then merge same-class boxes with IoU > 0.5 or one inside another. M001 shows duplicate survivor boxes.
   - **Across frames:** cluster same-class ground points within a gate.
   - **Across vehicles:** each vehicle's track is kept, and the per-marker record holds `observers`.
6. **Timestamps.** Every result carries the frame's `stamp_s` (WORLD_SIM) and the pose's `autopilot_s`.
   - Pairs further apart than the confirm window are not same-frame evidence.
   - Results that arrive late (worker delay) are processed with their original frame stamp and pose, never with "now".
7. **Missing data.**
   - **Marker found, no object:** `MARKER_ONLY`, a valid outcome. The object may be occluded or too small.
   - **Object with no marker:** `UNASSOCIATED_OBJECT`, kept as a candidate for revisit.
   - **Detector failed:** the marker report proceeds unchanged and is flagged `objects: DETECTOR_UNAVAILABLE`.
8. **Every association record carries:**
   - the evidence list (`observation_id`s, box indexes, the image sha256 of each frame);
   - σ values;
   - the decision state;
   - the reason.

### 4.3 States
`NO_EVIDENCE` → `CANDIDATE` → `CONFIRMED_ASSOCIATION`. Alternatively `AMBIGUOUS`, `CLASS_CONFLICT`, `MARKER_ONLY` or `UNASSOCIATED_OBJECT`. All are reportable; only `CONFIRMED_ASSOCIATION` asserts "site *m* contains class *c*".

---

## 5. Evidence and GCS reporting (PLANNED)
- **Marker report:** the ArUco report (`TargetDetection` → `ReportPacket`) and its 10 s clock are **unchanged**.
- **New `SiteAssessment` event:**
  - Content: `marker_id`, association state, class, confidence, evidence list, σ, `model.weights_sha256`, `model_id`.
  - When sent: on each state change, as a separate report linked to the marker's `detection_id`.
  - Transport: the same `ReportLink` and `GcsReportReceiver` hash-verified evidence path.
- **Evidence:** the full frame JPEG via the existing `EvidenceStore`, plus a JSON sidecar listing the boxes (pixel coordinates, class, confidence) and the frame identity. Crops are optional.
- **Reporting deadline for object assessments:** **UNKNOWN**. No official rule has been seen saying whether object classification is scored or timed.
