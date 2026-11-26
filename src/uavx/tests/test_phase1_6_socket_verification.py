"""Run outside the socket-restricted sandbox."""
import socket
import time

from uavx.perception.aruco_detector import ArUcoDetector
from uavx.perception.camera_pipeline import CameraPipeline, PoseHistory, SimClockTracker
from uavx.perception.camera_source import FrameReceiver, encode_frame
from uavx.perception.candidates import CandidateTracker
from uavx.perception.verification import VerificationCoordinator
from uavx.flight.airspace_reservation import AirspaceReservations
from uavx.tests.test_phase2e_camera_pipeline import feed_pose, frame_of, pose_at, render


def test_socket_frames_create_candidate_then_confirmation():
    poses, clock = PoseHistory(), SimClockTracker()
    sightings = []
    pipeline = CameraPipeline(ArUcoDetector(), poses, clock, verify_max_alt_m=15,
                              on_sighting=lambda *args: sightings.append(args))
    coordinator = VerificationCoordinator(pipeline, CandidateTracker(), distance_m=8, max_age_s=20, timeout_s=10)
    receiver = FrameReceiver(port=0)
    receiver.start()
    try:
        with socket.create_connection(('127.0.0.1', receiver.port), timeout=2) as sock:
            for seq, (z, stamp) in enumerate(((20, 100), (10, 100.1), (10, 100.2)), 1):
                pose = pose_at(z=z, t=stamp)
                feed_pose(poses, clock, pose)
                frame = frame_of(render(pose, [(4, pose.x, pose.y)]), seq, stamp)
                sock.sendall(encode_frame(frame))
                deadline = time.monotonic() + 3
                received = []
                while not received and time.monotonic() < deadline:
                    received = receiver.drain()
                    if not received:
                        time.sleep(.01)
                assert len(received) == 1
                pipeline.process(received[0])
                assert len(sightings) == (1 if seq == 3 else 0)
        assert coordinator.gate.events[0]['marker_id'] == 4
    finally:
        receiver.stop()


def test_socket_camera_confirmation_with_reserved_approach():
    """Exercise the camera transport while the verifier holds its route grant."""
    airspace = AirspaceReservations(20, 1, 5)
    route = airspace.make(((0, 0, 20), (0, 0, 10), (0, 0, 20)), 0, verification=True)
    other = airspace.make(((100, 0, 20), (100, 100, 20)), 0)
    assert airspace.grant('traffic', other, {})
    assert airspace.grant('verifier', route, {'traffic': True}, verification=True)
    try:
        test_socket_frames_create_candidate_then_confirmation()
        crossing = airspace.make(((100, 0, 20), (0, 0, 20)), 1)
        assert not airspace.grant('traffic', crossing, {'verifier': True})
    finally:
        airspace.release('verifier')
