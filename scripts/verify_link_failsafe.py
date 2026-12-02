#!/usr/bin/env python3
"""
E-D1: DISARMED check that the AUTOPILOT notices when the process holding the companion heartbeat dies or freezes.

Independent of the mission. This process only LISTENS (on the vehicle's extra_out port). A child process holds the
mission port and the heartbeat, exactly as the mission does. The child is made to fail four ways:
  exit     it is ended abruptly by a signal, with no cleanup
  freeze   it is stopped by the operating system (SIGSTOP)
  stall    its link thread keeps running but its supervision stops renewing the heartbeat lease
  conflict as stall, but a second heartbeat source with sysid 250 keeps sending: the loss must be HIDDEN (that is the
           hazard, shown on purpose), and must be reported once that source ends too
Also: drill (the mission's own disarmed drill, without the mission) and a 10 min false-alarm observation.
After every failure a new heartbeat must clear the failsafe. Detection is timed on both the wall clock and the
autopilot's (simulated) clock. No failsafe after a loss means it was not seen, or another sysid-250 sender exists.
Each time the autopilot itself must report a failsafe (HEARTBEAT.system_status becomes CRITICAL, or "GCS Failsafe").
Nothing is armed and no flight command, mode change or parameter write is sent: the child sends heartbeats and reads
parameters. Refuses if the vehicle is armed. Anything not observed is a FAILURE.

A disarmed ArduCopter takes no action, so this proves detection; that the armed action is LAND is checked from the
parameters (failsafe_audit.gcs_failsafe_action). An armed test needs its own authorization.

usage: verify_link_failsafe.py --manifest M --vehicle NAME --out result.json      exit 0 only if everything passed
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, os.path.join(ROOT, "src"))

COMPANION = 250
MODES = ("drill", "exit", "freeze", "stall", "conflict")
OBSERVE_MIN_S = 600.0
LEASE_S = 4.0         # COMPANION_LEASE_WALL_S; a test asserts they agree
CRITICAL = 5      # MAV_STATE_CRITICAL: ArduCopter reports it while any failsafe is active


def child(endpoint: str, sysid: int, out: str, conflict: bool = False, drill: bool = False) -> int:
    from uavx.flight.ardupilot_interface import ArduPilotFlightInterface
    from uavx.safety.failsafe_audit import AUDIT_PARAMS, prearm_failsafe_problems
    parent = os.getppid()
    i = ArduPilotFlightInterface("verify", sysid=sysid, mavlink_endpoint=endpoint)
    i.enable_companion_heartbeat(COMPANION)
    i.renew_companion_lease()
    if not i.connect(30.0, request_streams=False) or i.telemetry.armed:
        return 3
    i.renew_companion_lease(30.0)
    params = i.read_params(AUDIT_PARAMS)
    res = {"params": params, "problems": prearm_failsafe_problems(params, COMPANION)}
    if drill:
        i.renew_companion_lease(300.0)
        res["drill"] = i.link_failsafe_drill()
        i.close()
    with open(out + ".tmp", "w") as fh:
        json.dump(res, fh)
    os.replace(out + ".tmp", out)
    if drill:
        return 0

    def link():
        while True:
            i.poll_telemetry(0.1)
            time.sleep(0.05)
    threading.Thread(target=link, daemon=True).start()
    stalled = threading.Event()
    signal.signal(signal.SIGUSR1, lambda *_: stalled.set())
    # A child that outlived the verifier would keep sysid 250 alive and hide a later failure.
    while os.getppid() == parent:
        if not stalled.is_set():
            i.renew_companion_lease()
        elif conflict and not i.companion_lease_ok:
            i._conn.mav.heartbeat_send(18, 8, 0, 0, 4)     # plays ANOTHER program using sysid 250 (heartbeat only)
        time.sleep(0.5)
    return 4


class Watch:
    """Passive. Never sends."""

    def __init__(self, port: int, sysid: int):
        from pymavlink import mavutil
        self.sysid = sysid
        self.conn = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}")
        self.status = None
        self.armed = None
        self.last = None
        self.heartbeats = 0
        self.max_gap = 0.0
        self.boot = None           # autopilot (simulated) clock, seconds
        self.trips = 0             # changes into CRITICAL: a brief failsafe between two samples still counts
        self.texts = []
        self.foreign = set()

    def poll(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            m = self.conn.recv_match(blocking=True, timeout=0.1)
            if m is None or m.get_type() == "BAD_DATA":
                continue
            if m.get_srcSystem() != self.sysid:
                self.foreign.add(m.get_srcSystem())
                continue
            if m.get_srcComponent() != 1:
                continue
            boot = getattr(m, "time_boot_ms", None)
            if boot is not None:
                if self.boot is not None and boot / 1000.0 < self.boot - 5.0:
                    raise RuntimeError("the autopilot restarted during the check")
                self.boot = boot / 1000.0
            if m.get_type() == "HEARTBEAT":
                now = time.monotonic()
                if self.last is not None:
                    self.max_gap = max(self.max_gap, now - self.last)
                self.trips += m.system_status == CRITICAL and self.status != CRITICAL
                self.status, self.last = m.system_status, now
                self.heartbeats += 1
                self.armed = bool(m.base_mode & 128)
                if self.armed:
                    raise RuntimeError("vehicle is ARMED: stopped")
            elif m.get_type() == "STATUSTEXT":
                self.texts.append(m.text if isinstance(m.text, str) else m.text.decode("utf-8", "ignore"))

    def until(self, cond, limit_s: float) -> bool:
        end = time.monotonic() + limit_s
        while time.monotonic() < end:
            self.poll(0.2)
            if self.last is None or time.monotonic() - self.last > 10.0:
                continue                                   # no fresh autopilot heartbeat: nothing can be concluded
            if cond():
                return True
        return False

    def quiet(self, seconds: float) -> dict:
        """No failsafe for `seconds`, and the autopilot heard throughout. Silence is a problem, never a pass."""
        t0, b0, n0, trips0, h0 = time.monotonic(), self.boot, len(self.texts), self.trips, self.heartbeats
        self.max_gap, problem = 0.0, ""
        while time.monotonic() - t0 < seconds and not problem:
            self.poll(0.2)
            if self.last is None or time.monotonic() - self.last > 10.0 or self.max_gap > 10.0:
                problem = "the autopilot was not heard for 10 s"
            elif self.status == CRITICAL or self.trips > trips0 or \
                    any(t.startswith("GCS Failsafe") and "Cleared" not in t for t in self.texts[n0:]):
                problem = "a failsafe was reported although the heartbeat was being sent"
        wall = time.monotonic() - t0
        if not problem and (b0 is None or self.boot is None or self.boot <= b0):
            problem = "the autopilot's clock was not seen to advance"
        sim = None if b0 is None or self.boot is None else self.boot - b0
        return {"ok": not problem, "detail": problem or "quiet", "wall_s": round(wall, 2),
                "sim_s": None if sim is None else round(sim, 2), "rtf": None if sim is None else round(sim / wall, 3),
                "heartbeats": self.heartbeats - h0, "max_heartbeat_gap_s": round(self.max_gap, 2)}


class Child:
    """The stand-in mission process. Ended on every path; SIGKILL is never used."""

    def __init__(self, v, *flags):
        self.side = os.path.join(os.environ.get("TMPDIR", "/tmp"), f"ed1_{os.getpid()}_{time.monotonic_ns()}.json")
        self.proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--child", v.mavlink_endpoint,
                                      "--sysid", str(v.sysid), "--side", self.side, *flags])

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGCONT)
            self.proc.terminate()
            self.proc.wait(10)
        for p in (self.side, self.side + ".tmp"):
            if os.path.exists(p):
                os.remove(p)

    def ready(self, watch, limit_s: float):
        """Its report, or None if it did not start."""
        if not watch.until(lambda: os.path.exists(self.side) or self.proc.poll() is not None, limit_s) \
                or not os.path.exists(self.side):
            return None
        with open(self.side) as fh:
            return json.load(fh)


def restored(watch, v, limit_s: float) -> dict:
    """A returning heartbeat must make the autopilot announce that the failsafe cleared."""
    n = len(watch.texts)
    with Child(v) as c:
        if c.ready(watch, limit_s) is None:
            return {"ok": False, "detail": "the heartbeat process did not start"}
        ok = watch.until(lambda: watch.status != CRITICAL
                         and any(t.startswith("GCS Failsafe Cleared") for t in watch.texts[n:]), limit_s)
        return {"ok": ok, "detail": "cleared" if ok else "the failsafe did not clear when the heartbeat returned"}


def check_mode(watch, v, mode: str, limit_s: float, quiet_s: float) -> dict:
    r = {"ok": False, "detail": ""}
    with Child(v, *(["--conflict"] if mode == "conflict" else [])) as c:
        rep = c.ready(watch, limit_s)
        if rep is None:
            return {**r, "detail": f"the heartbeat process did not start (exit {c.proc.poll()})"}
        r.update(rep)
        if r["problems"]:
            return {**r, "detail": "configuration: " + "; ".join(r["problems"])}
        if not watch.until(lambda: watch.status != CRITICAL, limit_s):
            return {**r, "detail": "autopilot reports a failsafe while the heartbeat is being sent"}
        r["quiet"] = watch.quiet(quiet_s)
        if not r["quiet"]["ok"]:
            return {**r, "detail": r["quiet"]["detail"]}
        if mode == "conflict":
            # Another sender of sysid 250 must be shown to hide the loss (why none may exist); its end must be noticed.
            c.proc.send_signal(signal.SIGUSR1)
            r["masked"] = watch.quiet(LEASE_S + 3.0 * float(r["params"]["FS_GCS_TIMEOUT"]) / max(r["quiet"]["rtf"], 0.1))
            if not r["masked"]["ok"]:
                return {**r, "detail": "control failed: " + r["masked"]["detail"]}
        t0, b0, n = time.monotonic(), watch.boot, len(watch.texts)
        c.proc.send_signal({"freeze": signal.SIGSTOP, "stall": signal.SIGUSR1}.get(mode, signal.SIGUSR2))  # USR2: dies
        if not watch.until(lambda: watch.status == CRITICAL, limit_s):
            return {**r, "detail": f"autopilot did NOT report a failsafe within {limit_s:.0f} s of the failure"}
        wall, sim, timeout = time.monotonic() - t0, watch.boot - b0, float(r["params"]["FS_GCS_TIMEOUT"])
        watch.poll(1.0)
        r.update(detected_wall_s=round(wall, 2), detected_sim_s=round(sim, 2), rtf=round(sim / wall, 3),
                 announced=any(t.startswith("GCS Failsafe") and "Cleared" not in t for t in watch.texts[n:]))
        # The timeout runs on the simulated clock; up to one heartbeat period, one lease and reporting delay (wall) around it.
        slack = 3.0 * max(1.0, sim / wall)
        if not timeout - slack <= sim <= timeout + slack + LEASE_S * max(1.0, sim / wall):
            return {**r, "detail": f"failsafe after {sim:.1f} simulated s, not consistent with FS_GCS_TIMEOUT {timeout:g}"}
        if mode in ("freeze", "stall") and c.proc.poll() is not None:
            return {**r, "detail": "the child ended instead of hanging"}
        if not r["announced"]:
            return {**r, "detail": "the autopilot did not announce 'GCS Failsafe'"}
    r["restored"] = restored(watch, v, limit_s)
    return {**r, "ok": r["restored"]["ok"], "detail": "autopilot reported the failsafe; " + r["restored"]["detail"]}


def run(manifest: dict, name: str, limit_s: float, quiet_s: float, modes, observe_s: float) -> dict:
    from uavx.flight.uavsim_binding import load_uavsim_manifest, select_uavsim_vehicle
    v = select_uavsim_vehicle(load_uavsim_manifest(manifest), name)
    if not v.extra_endpoints:
        raise RuntimeError("the manifest gives this vehicle no extra_out port to observe on")
    watch = Watch(int(str(v.extra_endpoints[0]).rsplit(":", 1)[-1]), int(v.sysid))
    res = {"vehicle": v.name, "sysid": int(v.sysid), "started_epoch_s": time.time(), "modes": {}, "ok": False,
           "error": None}
    try:
        for mode in modes:
            if mode == "drill":                            # the mission's own pre-arm drill, without the mission
                with Child(v, "--drill") as c:
                    rep = c.ready(watch, limit_s + 120.0)
                res["modes"][mode] = {**(rep or {}), "ok": bool(rep and not rep["problems"] and rep["drill"]["ok"]),
                                      "detail": rep["drill"]["detail"] if rep else "the drill did not finish"}
            else:
                res["modes"][mode] = check_mode(watch, v, mode, limit_s, quiet_s)
        if observe_s > 0:
            with Child(v) as c:
                if c.ready(watch, limit_s) is None or not watch.until(lambda: watch.status != CRITICAL, limit_s):
                    res["observe"] = {"ok": False, "detail": "the observation did not start"}
                else:
                    res["observe"] = watch.quiet(observe_s)
                    if c.proc.poll() is not None:
                        res["observe"].update(ok=False, detail="the heartbeat process ended during the observation")
        watch.poll(2.0)
        if watch.last is None or time.monotonic() - watch.last > 10.0 or watch.armed is not False:
            raise RuntimeError("no fresh proof at the end that the vehicle is disarmed")
    except Exception as exc:  # noqa: BLE001  keep what was measured
        res["error"] = repr(exc)
    res.update(heartbeats_seen=watch.heartbeats, armed_last=watch.armed, foreign_sysids_seen=sorted(watch.foreign),
               status_texts=watch.texts[-50:])
    res["ok"] = bool(modes) and res["error"] is None and all(m["ok"] for m in res["modes"].values()) \
        and res.get("observe", {"ok": True})["ok"]
    res["complete"] = set(modes) == set(MODES) and observe_s >= OBSERVE_MIN_S
    res["ok"] = res["ok"] and res["complete"]
    return res


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest")
    ap.add_argument("--vehicle")
    ap.add_argument("--out")
    ap.add_argument("--limit-s", type=float, default=60.0, help="wall seconds to wait for each autopilot reaction")
    ap.add_argument("--quiet-s", type=float, default=15.0)
    ap.add_argument("--modes", default=",".join(MODES))
    ap.add_argument("--observe-s", type=float, default=OBSERVE_MIN_S, help="false-alarm observation, wall seconds")
    ap.add_argument("--conflict", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--drill", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--child", help=argparse.SUPPRESS)
    ap.add_argument("--sysid", type=int, help=argparse.SUPPRESS)
    ap.add_argument("--side", help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    if a.child:
        return child(a.child, a.sysid, a.side, a.conflict, a.drill)
    if not (a.manifest and a.vehicle and a.out):
        ap.error("--manifest, --vehicle and --out are required")
    modes = [m for m in a.modes.split(",") if m]
    if not set(modes) <= set(MODES):
        ap.error("unknown mode")
    try:
        with open(a.manifest) as fh:
            res = run(json.load(fh), a.vehicle, a.limit_s, a.quiet_s, modes, a.observe_s)
    except Exception as exc:  # noqa: BLE001
        res = {"ok": False, "error": repr(exc)}
    with open(a.out, "w") as fh:
        json.dump(res, fh, indent=1, sort_keys=True)
    print(json.dumps(res, indent=1, sort_keys=True))
    return 0 if res["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
