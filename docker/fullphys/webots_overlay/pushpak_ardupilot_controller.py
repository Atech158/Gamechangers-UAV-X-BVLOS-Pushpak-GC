"""PUSHPAK Webots vehicle controller.

= ArduPilot's OFFICIAL Webots_Python vehicle bridge (webots_vehicle.WebotsArduVehicle, Copter-4.7.1, used unmodified
  and fetched + checksum-verified at setup, never vendored) for the flight-dynamics (FDM) UDP lock-step with SITL,
+ a camera sender speaking the existing PUSHPAK camera wire protocol to the mission's FrameReceiver (TCP 15800),
+ evidence counters: FDM packets sent / control packets received, written to $PUSHPAK_EVIDENCE_DIR.

This controller never generates motor commands of its own: motor speeds come only from SITL control packets,
exactly as in the official controller. With SITL disarmed, every motor command is zero.
"""
import argparse
import json
import os
import select
import socket
import struct
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
OFFICIAL = os.path.join(HERE, "..", "ardupilot_vehicle_controller")
sys.path.insert(0, OFFICIAL)
sys.path.insert(0, os.environ.get("PUSHPAK_WEBOTS_SRC", os.path.join(HERE, "..", "..", "..")))

from webots_vehicle import WebotsArduVehicle  # noqa: E402  (official ArduPilot file)
from pushpak_webots.camera_sender import FrameSender, frame_slot  # noqa: E402
from pushpak_webots.world import GIMBAL_CONTROLS, gimbal_joint_target  # noqa: E402
from pushpak_webots.motor_mapping import organiser_omega  # noqa: E402
# PUSHPAK_VEHICLE_DERIVED=<run>/organiser_vehicle.json (written by run_native.sh VEHICLE=organiser): organiser PWM->omega map
MOTOR_MAP = (json.load(open(os.environ["PUSHPAK_VEHICLE_DERIVED"]))["rotor"]
             if os.environ.get("PUSHPAK_VEHICLE_DERIVED") else None)


class CountingArduVehicle(WebotsArduVehicle):
    """Count FDM exchanges; optional legacy keepalive is unsafe for multi-vehicle timing.

    The accepted patched SITL refreshes its receive wall clock and does not need
    duplicate FDM packets during slow steps. Enable the legacy workaround only
    explicitly, for diagnosis of an unpatched SITL clock reset.
    """

    def __init__(self, *a, **kw):
        self._last_fdm = None
        self._last_fdm_wall = 0.0
        self.fdm_keepalive_sent = 0
        self.fdm_sent = 0
        self.ctrl_received = 0
        self.ctrl_stale_dropped = 0
        self.ctrl_nonzero = 0
        self.max_ctrl = 0.0
        self.first_ctrl_wall = None
        super().__init__(*a, **kw)

    def _handle_sitl(self, sitl_address="127.0.0.1", port=9002):
        """Discard queued servo resends that accumulate during slow Webots steps."""
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(('0.0.0.0', port))
        print(f"Listening for ardupilot SITL (I{self._instance}) at 127.0.0.1:{port}")
        self.robot.step(self._timestep)

        while not select.select([s], [], [], 0)[0]:
            if self.robot.step(self._timestep) == -1:
                s.close()
                self._webots_connected = False
                return

        print(f"Connected to ardupilot SITL (I{self._instance})")
        while True:
            readable, writable, _ = select.select([s], [s], [], 0)
            if writable:
                s.sendto(self._get_fdm_struct(), (sitl_address, port + 1))
            if readable:
                command = None
                while True:
                    try:
                        data = s.recv(512, socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if not data or len(data) < self.controls_struct_size:
                        continue
                    if command is not None:
                        self.ctrl_stale_dropped += 1
                    command = struct.unpack(self.controls_struct_format, data[:self.controls_struct_size])
                if command is None:
                    continue
                self._handle_controls(command)
                if self.robot.step(self._timestep) == -1:
                    break

        s.close()
        self._webots_connected = False
        print(f"Lost connection to Webots (I{self._instance})")

    def _get_fdm_struct(self):
        self.fdm_sent += 1
        pkt = super()._get_fdm_struct()
        self._last_fdm, self._last_fdm_wall = pkt, time.monotonic()
        return pkt

    def keepalive_loop(self, sitl_address, stop, gap_s=0.05):
        import socket
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        port = 9002 + 10 * self._instance + 1          # SITL's FDM input port (official convention)
        while not stop.is_set() and self.webots_connected():
            if self._last_fdm is not None and self.ctrl_received > 0 and time.monotonic() - self._last_fdm_wall > gap_s:
                try:
                    sock.sendto(self._last_fdm, (sitl_address, port))
                    self.fdm_keepalive_sent += 1
                except OSError:
                    pass
                self._last_fdm_wall = time.monotonic()
            time.sleep(0.01)
        sock.close()

    def enable_gimbal(self):
        """Gimbal: SITL servo outputs 9/10/11 -> 3 Webots joints, as the organisers' ArduPilotPlugin does in Gazebo."""
        self.gimbal = {}
        for axis in GIMBAL_CONTROLS:
            m = self.robot.getDevice(f"gimbal_{axis}")
            if m is None:
                raise RuntimeError(f"--gimbal given but device gimbal_{axis} is missing from the world")
            sen = self.robot.getDevice(f"gimbal_{axis}_sensor")
            sen.enable(int(self.robot.getBasicTimeStep()))
            self.gimbal[axis] = (m, sen)
        self.gimbal_pwm = {}

    def gimbal_state(self):
        if not getattr(self, "gimbal", None):
            return None
        return {"pwm": dict(self.gimbal_pwm),
                "joint_rad": {a: round(s.getValue(), 4) for a, (_m, s) in self.gimbal.items()}}

    def _handle_controls(self, command):
        if getattr(self, "gimbal", None):
            for axis, (m, _s) in self.gimbal.items():
                v = command[GIMBAL_CONTROLS[axis]["servo_index"]]
                if v > 0:                      # SIM_Webots_Python sends (pwm - 1000) / 1000; <= 0 = not driven
                    pwm = 1000.0 + 1000.0 * v
                    self.gimbal_pwm[axis] = round(pwm)
                    m.setPosition(gimbal_joint_target(axis, pwm))
        self.ctrl_received += 1
        if self.first_ctrl_wall is None:
            self.first_ctrl_wall = time.time()
        motors = [c for c in command[:len(self._motors)] if c >= 0]
        m = max(motors) if motors else 0.0
        self.max_ctrl = max(self.max_ctrl, m)
        if m > 0:
            self.ctrl_nonzero += 1
        if MOTOR_MAP is not None:
            # organisers' ArduPilotPlugin VELOCITY control (uavsim/registry/airframes/iris/bindings/ardupilot.sdf.j2):
            # omega = |multiplier| * clamp((pwm - servo_min) / (servo_max - servo_min), 0, 1); spin direction is carried
            # by the Webots Iris thrustConstants sign, as in the official proto. Thrust-linearized the same way the
            # official webots_vehicle.py linearizes Webots' quadratic Propeller law for the stock path (see
            # pushpak_webots/motor_mapping.py; W-FINAL-02 fix for the W-FINAL-01 §3-4 ~32%-of-hover-thrust bug).
            lo, hi, wmax = MOTOR_MAP["servo_min"], MOTOR_MAP["servo_max"], MOTOR_MAP["max_omega_rad_s"]
            for i, mot in enumerate(self._motors):
                mot.setVelocity(organiser_omega(command[i], lo, hi, wmax))
            return None
        return super()._handle_controls(command)


def camera_loop(vehicle, sender, period_s, stop, stats):
    cam = vehicle.camera
    w, h = cam.getWidth(), cam.getHeight()
    last_slot = -1
    while not stop.is_set() and vehicle.webots_connected():
        t = vehicle.robot.getTime()
        slot = frame_slot(t, period_s)
        if slot != last_slot and slot > 0:
            img = cam.getImage()       # BGRA, 4 bytes/pixel (Webots Camera.getImage)
            if img:
                stamp = slot * period_s   # the sampling instant of this image in simulation time
                sender.send(stamp, w, h, "bgra8", w * 4, bytes(img))
                stats["last_stamp_s"] = stamp
            last_slot = slot
        time.sleep(0.002)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motors", required=True)
    ap.add_argument("--instance", type=int, default=0)
    ap.add_argument("--uav-id", required=True)
    ap.add_argument("--camera", default=None)
    ap.add_argument("--camera-fps", type=int, default=10)
    ap.add_argument("--frame-host", default="127.0.0.1")
    ap.add_argument("--frame-port", type=int, default=15800)
    ap.add_argument("--topic", default=None)
    ap.add_argument("--sitl-address", default="127.0.0.1")
    ap.add_argument("--gimbal", action="store_true", help="drive gimbal_{roll,pitch,yaw} from SITL servo 9/10/11")
    a = ap.parse_args()
    motors = [m.strip() for m in a.motors.split(",")]
    vehicle = CountingArduVehicle(motor_names=motors, camera_name=a.camera, camera_fps=a.camera_fps,
                                  instance=a.instance, sitl_address=a.sitl_address)
    if a.gimbal:
        vehicle.enable_gimbal()
    evid = os.environ.get("PUSHPAK_EVIDENCE_DIR")
    stop = threading.Event()
    stats = {"uav_id": a.uav_id, "instance": a.instance, "fdm_port": 9002 + 10 * a.instance}
    sender = None
    if os.environ.get("PUSHPAK_FDM_KEEPALIVE", "0") == "1":
        threading.Thread(target=vehicle.keepalive_loop, args=(a.sitl_address, stop), daemon=True).start()
    if a.camera:
        sender = FrameSender(a.uav_id, a.topic or f"/{a.uav_id}/camera/image_raw", a.frame_host, a.frame_port)
        threading.Thread(target=camera_loop, args=(vehicle, sender, 1.0 / a.camera_fps, stop, stats),
                         daemon=True).start()
    print(f"[pushpak] controller up: {a.uav_id} instance {a.instance} camera={a.camera}", flush=True)
    t0 = time.time()
    while vehicle.webots_connected():
        time.sleep(1.0)
        stats.update({"wall_s": round(time.time() - t0, 1), "sim_time_s": round(vehicle.robot.getTime(), 3),
                      "fdm_packets_sent": vehicle.fdm_sent, "control_packets_received": vehicle.ctrl_received,
                      "ctrl_stale_dropped": vehicle.ctrl_stale_dropped,
                      "fdm_keepalive_sent": vehicle.fdm_keepalive_sent,
                      "control_packets_nonzero_motor": vehicle.ctrl_nonzero, "max_motor_command": vehicle.max_ctrl,
                      "webots_gps_xyz": [round(c, 3) for c in vehicle.gps.getValues()],
                      "camera": sender.stats() if sender else None, "gimbal": vehicle.gimbal_state()})
        if evid:
            tmp = os.path.join(evid, f"controller_{a.instance}.json.tmp")
            with open(tmp, "w") as f:
                json.dump(stats, f)
            os.replace(tmp, os.path.join(evid, f"controller_{a.instance}.json"))
    stop.set()
    if sender:
        sender.close()


if __name__ == "__main__":
    main()
