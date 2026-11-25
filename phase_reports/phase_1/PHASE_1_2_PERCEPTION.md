# Phase 1.2: camera field of view and five-class detector (offline)

25 Nov 2026. Base `f2bf6a9`. Separate from the first-flight baseline. **No live camera, no simulator, no flight.**

## 1. Field of view
Official camera at organisers' `f837dfa` (`gimbal_small_3d/model.sdf`, manual 5.2): 640 x 480, horizontal 2.0 rad, 10 Hz. `ArUcoDetector` and `PerceptionConfig` defaulted to 60 x 45 degrees, scaling ground offsets by 0.37 horizontally (0.35 vertically). Now 114.59 x 98.86 degrees (square pixels); a test ties them to `camera_pipeline`, and both projections agree at nadir. Explicit values still win: `config/forest_rescue_phase1.yaml` still says 60 x 45 and the legacy coverage planner keeps its own 60 x 45 (narrower swath, not changed).

## 2. Detector
- M001, `c847a45dec3212c382ca36f8efb15749584d3abb518d7d09f3e955dbf8f80586`, matches its training manifest; a copy outside Git in `/home/azureuser/uavx-artifacts/models/m001/`. Only weights crossed from the training workspace; its interpreter is named by configuration.
- Runs in its own low-priority process; one worker thread; newest frame per vehicle wins; every read and write is time-bounded; three errors switch it off. Markers and flight never wait for it.
- Input: the same RGB camera frame, pose from the vehicle's own telemetry. Nothing else.
- Off by default and absent from both first-flight files.

## 3. Candidate, verification, report
Detector boxes create candidates only. With `verify_max_alt_m` set, markers seen from higher are candidates too; confirmation needs two frames at or below it, and **the 10 s clock starts at that confirmation**. Boxes alone never report. Two candidates that could explain one marker stay AMBIGUOUS.
**Default off**, so existing missions still confirm at any altitude: today's search layers (20 m and up) would otherwise never report, because nothing descends to a candidate yet.

## 4. Offline results
Real M001 on 39 prerecorded frames: 48 boxes (survivor 8, wreckage 12, tent 12, supply_crate 7, signal_fire 9), the same per-class counts as AI-01's published TP+FP; median 25 ms, max 44 ms, 446 MB, idle 16-core host. Blank frame: none. This shows that the integration reproduces AI-01, not accuracy in flight.

## 5. Not done
Descent to candidates (flight behaviour; needs its own gates and authorization), association of class with marker in the report, calibration of thresholds, multi-vehicle CPU load beside Webots and SITL, test seeds, live camera. Which model to use in the final run is a user decision.
