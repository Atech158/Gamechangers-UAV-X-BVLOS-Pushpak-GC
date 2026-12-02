"""Offline computation benchmark: 14 vehicles, 200 s at 5 Hz, bounded pose history."""
import time
from uavx.perception.camera_pipeline import PoseHistory, PoseSample
from uavx.flight.staged_geometry import predicted_closest_distance

history = PoseHistory()
start = time.perf_counter()
for tick in range(1000):
    for i in range(14):
        history.add(str(i), PoseSample(tick / 5, i * 25., 0., 25., 0.))
fill = time.perf_counter() - start
start = time.perf_counter()
for tick in range(1000):
    for i in range(14):
        history.at(str(i), 150.0 + (tick % 200) / 5)
    for i in range(14):
        for j in range(i + 1, 14):
            predicted_closest_distance((i * 25., 0., 25.), (0., 0., 0.),
                                       (j * 25., 0., 25.), (0., 0., 0.), 5.)
elapsed = time.perf_counter() - start
print(f'14 vehicles, 200 s at 5 Hz: fill {fill:.4f}s; 1000 lookup+pair ticks {elapsed:.4f}s ({elapsed / 1000:.6f}s/tick); retained {len(history._samples["0"])} poses/vehicle')
