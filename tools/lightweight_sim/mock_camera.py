"""Frame source and detector stand-in; all tracking/reporting remains in uavx."""
import math
import numpy as np
from uavx.perception.camera_pipeline import RawCameraFrame
from .environment import visible


class CameraSource:
    def __init__(self, instances, targets, clock, hfov, *, period_s=1.):
        self.instances, self.targets, self.clock, self.hfov = instances, targets, clock, hfov
        self.period_s, self.last = period_s, -period_s
        self.frames_received = self.frames_dropped = 0
        self.sequence = {}
        self.detections = {}
        self.key = 0

    def start(self):
        pass

    def stop(self):
        pass

    def drain(self):
        now = self.clock.now
        if now <= 0 or now - self.last < self.period_s - 1e-7:
            return []
        self.last = now
        frames = []
        width, height = 160, 120
        focal = (width / 2.) / math.tan(self.hfov / 2.)
        for name, backend in sorted(self.instances.items()):
            if not backend.state.connected:
                continue
            s = backend.state
            found = []
            for target in self.targets:
                if not visible(target, s, now, self.hfov, height / width):
                    continue
                # Nadir camera: x image is east, y image is south at yaw zero.
                yaw = math.radians(s.yaw_deg)
                east, north = target['x'] - s.local_x_m, target['y'] - s.local_y_m
                right = -north * math.sin(yaw) + east * math.cos(yaw)
                forward = north * math.cos(yaw) + east * math.sin(yaw)
                u, v = width / 2 + right * focal / s.relative_altitude_m, height / 2 - forward * focal / s.relative_altitude_m
                found.append((target['id'], u, v))
            self.key += 1
            key = self.key
            self.detections[key] = found
            data = key.to_bytes(4, 'big') + bytes([240]) * (width * height - 4)
            seq = self.sequence.get(name, 0) + 1
            self.sequence[name] = seq
            frames.append(RawCameraFrame(name, backend.vehicle.camera_ros_topic, seq, now, width, height, 'mono8', width, data))
        self.frames_received += len(frames)
        return frames

    def detect_markers(self, image):
        key = int.from_bytes(image[0, :4].tobytes(), 'big')
        found = self.detections.pop(key, [])
        corners = [np.array([[[u-4,v-4],[u+4,v-4],[u+4,v+4],[u-4,v+4]]], dtype=np.float32) for _, u, v in found]
        ids = np.array([[i] for i, _, _ in found], dtype=np.int32) if found else None
        return corners, ids

    def is_valid_id(self, marker_id):
        return 0 <= marker_id < 50
