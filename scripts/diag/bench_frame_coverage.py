"""Offline FrameCoverage benchmark; 640x480 RGB frames, 10 Hz per vehicle."""
import math
import statistics
import time
from uavx.config import load_mission_config
from uavx.perception.camera_pipeline import NADIR_Q, PoseSample, RawCameraFrame
from uavx.search.frame_coverage import FrameCoverage

cfg = load_mission_config('config/l_chain_14uav.yaml')
for fleet in (2, 14):
    topics = {f'u{i}': f'/camera/{i}' for i in range(fleet)}
    coverage = FrameCoverage((-500, 500, -500, 500), cfg.search.subcell_size_m, topics,
                             math.radians(cfg.perception.hfov_deg), cfg.perception.coverage_max_pose_age_s,
                             cfg.perception.coverage_max_tilt_deg, 15, 25)
    data = bytes(640 * 480 * 3)
    times = []
    for tick in range(30):
        stamp = 1 + tick / 10
        for i, (name, topic) in enumerate(topics.items()):
            frame = RawCameraFrame(name, topic, tick, stamp, 640, 480, 'rgb8', 640 * 3, data)
            pose = PoseSample(stamp, -400 + i * 55 + tick * .2, -100 + i * 10, 25, 17, NADIR_Q)
            start = time.perf_counter()
            assert coverage.observe(frame, pose, 0)
            times.append((time.perf_counter() - start) * 1000)
    print(f'{fleet} UAVs, {len(times)} frames: mean {statistics.mean(times):.3f} ms/frame, '
          f'p95 {sorted(times)[int(.95 * (len(times)-1))]:.3f} ms, '
          f'10 Hz fleet CPU-equivalent {statistics.mean(times) * fleet / 1000 * 10:.2f} s/s')
