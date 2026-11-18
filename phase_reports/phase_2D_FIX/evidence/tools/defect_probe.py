"""Phase 2D-FIX: mocked probes of the defects found in the audit. Run against any source tree:
   PYTHONPATH=<tree>/src python defect_probe.py   (run from the repository root for its relative config paths)
Every probe uses fake autopilots; none of this is flight evidence."""
import asyncio, json, logging, sys, tempfile, time
from pathlib import Path
logging.disable(logging.CRITICAL)
sys.argv = sys.argv[:1]
import uavx
from uavx.tests import test_phase2c_guarded_rts as c, test_phase2d_compliance as d
from uavx.flight.ardupilot_async_backend import AsyncArduPilotBackend
from uavx.flight.guarded_rts import RtsOutcome, RtsResult, RtsPolicy
from uavx.telemetry.metrics_verifier import MetricsVerifier
print("tree:", Path(uavx.__file__).resolve().parent)
tmp = Path(tempfile.mkdtemp())

# P1: return fails over the forest with the battery running down, through the real procedure
class Drain(c.KinematicAutopilot):
    def __init__(self, **k):
        super().__init__(**k); self.modelled_battery_pct = 30.0; self.s0 = self.sim
    def _sleep(self, s):
        super()._sleep(s); self.modelled_battery_pct = max(0.0, 30.0 - 100.0 * (self.sim - self.s0) / 1200.0)
ap = Drain(enu=(0.0, 0.0, 20.0)); ap.stuck_until_sim = 1e9
fields = RtsPolicy.__dataclass_fields__
policy = RtsPolicy(endurance_s=1200.0, cruise_speed_mps=4.8) if "endurance_s" in fields else RtsPolicy()
res = ap.make(policy=policy).run()
print(f"P1 failed return over forest, draining battery: outcome={res.outcome.value} battery_end={ap.modelled_battery_pct:.1f}% LAND_commanded={'LAND' in ap.mode_requests}")

# P2: low battery while GPS is lost, whole orchestrator on the Phase 2D fake backend
class B(d.SimBackend):
    return_sims = []
    async def return_to_launch(self):
        B.return_sims.append(round(self.sim_time_s - self.t0_sim, 1))
        return await super().return_to_launch()
    async def forced_land(self):
        self.commands.append("forced_land"); self.rts_requested = True
        self.state.armed = self.state.in_air = False; self.state.flight_mode = "LAND"; return True
d.SimBackend.instances, d.SimBackend.sim_rate, d.SimBackend.takeoff_ok = [], 20.0, True
def faults(b, sim):
    if sim > 1: b.state.gps_fix_type = "FIX_0"
    if sim > 2: b.battery_override = 15.0
d.SimBackend.script = faults; d.orch_mod.AsyncArduPilotBackend = B
orch, summary, b = d.run_sim_mission(tmp / "p2", max_duration=8.0)
print(f"P2 GPS lost at 1 s, battery 15% at 2 s, mission ceiling 8 s: return started at sim s {B.return_sims} (any entry is a transit without GPS); "
      f"landing commands={[x for x in b.commands if x in ('land_if_open_ground', 'forced_land')]}")

# P3: return ended TELEMETRY_LOST, then the link comes back
class I(d.LandFakeAdapter):
    def __init__(self):
        super().__init__((-300.0, 0.0)); self.telemetry.flight_mode = "GUIDED"; self.n = 0
    def return_to_spawn_guarded(self, **k):
        self.n += 1; return RtsResult(RtsOutcome.TELEMETRY_LOST if self.n == 1 else RtsOutcome.LANDED_AT_SPAWN)
    def rx_age_s(self, kind): return 0.1
async def p3():
    i = I(); be = AsyncArduPilotBackend(d.make_vehicle(), interface=i, safe_landing_zone=c.ZONE)
    await be.return_to_spawn(); await be.return_to_spawn(); return i.n, be.rts_outcome.outcome.value
print("P3 return lost telemetry, link back: attempts=%d final=%s" % asyncio.run(p3()))

# P4: packet delivery with zero packets, through metrics, verifier and relay
d.SimBackend.instances, d.SimBackend.script = [], (lambda b, sim: setattr(b.state, "flight_mode", "LAND") if sim > 0.5 else None)
orch, summary, b = d.run_sim_mission(tmp / "p4")
v = json.loads((Path(orch.flight_logger.run_dir) / "verified_metrics_report.json").read_text())
print(f"P4 zero packets: generated={summary.total_packets_generated} summary_pdr={summary.packet_delivery_ratio} verified_pdr={v['packet_delivery_ratio']} relay_pdr={orch.relay_manager.packet_delivery_ratio} relay_loss_pct={orch.relay_manager.packet_loss_rate_percent}")

# P5: a stale heartbeat with position still flowing
from uavx.safety.failsafe_policy import FailsafeInputs, FailsafeSupervisor
kw = dict(wall_s=0.0, sim_s=0.0, airborne=True, armed=True, mode="GUIDED", link_age_wall_s=0.5, gps_fix=6, gps_age_wall_s=0.5,
          battery_pct=80.0, battery_age_wall_s=0.5, rts_active=False, distance_to_target_m=None)
if "heartbeat_age_wall_s" in FailsafeInputs.__dataclass_fields__: kw["heartbeat_age_wall_s"] = 300.0
print("P5 no heartbeat for 300 s, position flowing:", FailsafeSupervisor().evaluate(FailsafeInputs(**kw)).action.value)
