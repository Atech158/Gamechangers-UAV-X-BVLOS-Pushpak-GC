"""DEMO1 CHUNK1 Milestone 2: minimal disturbance console.

A SEPARATE Starlette app on its own port (never the GCS dashboard, which has no auth and no
disturbance route). Binds 127.0.0.1 only, off by default. Token auth: a random token is written
to <log-dir>/demo1/console_token and must be supplied as `?token=` or an `X-Demo-Token` header.

Injections go through the existing DisturbanceManager, acting on the LIVE orchestrator
(SwarmOrchestrator.inject_disturbance -> DisturbanceManager.submit_request): an ack is only ever
read back from the real DisturbanceEventRecord the manager produced, never fabricated. SAFE STOP
calls the orchestrator's existing abort/RTL safety path (_request_stop): it never disarms an
airborne vehicle and never kills the simulator.

Comms outage and packet loss here act on the mission relay/link layer (DisturbanceManager's
link_overrides), not the SITL MAVLink socket; the page says so. A real SITL link impairment needs
a separate adapter and is out of scope for this chunk.
"""
from __future__ import annotations

import json
import logging
import secrets
import time
from pathlib import Path
from typing import Any, Dict, Optional

from starlette.applications import Starlette
from starlette.requests import Request
from starlette.responses import FileResponse, HTMLResponse, JSONResponse
from starlette.routing import Route

logger = logging.getLogger(__name__)

DEFAULT_PORT = 8765


def _telemetry_snapshot(orch: Any) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for uav_id, drone in getattr(orch, "drones", {}).items():
        st = drone.state
        out[uav_id] = {
            "armed": bool(st.armed), "mode": st.flight_mode,
            "altitude_m": round(float(st.relative_altitude_m), 2),
            "x_m": round(float(st.local_x_m), 2), "y_m": round(float(st.local_y_m), 2),
            "battery_pct": round(float(st.battery_percentage), 1),
            "failed": uav_id in getattr(orch, "failed_nodes", set()),
        }
    return out


def _demo1_snapshot(orch: Any) -> Dict[str, Any]:
    ev = getattr(orch, "demo1_evidence", None)
    if ev is None:
        return {"enabled": False}
    frames = {u: str(p) for u in ev.frames_seen if (p := ev.latest_frame_path(u)) is not None}
    recent_det, recent_aruco = [], []
    try:
        det_lines = ev._det_path.read_text().splitlines()[-10:]
        recent_det = [json.loads(line) for line in det_lines]
    except OSError:
        pass
    try:
        aruco_lines = ev._aruco_path.read_text().splitlines()[-10:]
        recent_aruco = [json.loads(line) for line in aruco_lines]
    except OSError:
        pass
    return {"enabled": True, "frames_seen": dict(ev.frames_seen), "latest_frames": frames,
            "recent_detections": recent_det, "recent_aruco": recent_aruco}


class DisturbanceConsole:
    def __init__(self, orchestrator: Any, log_dir: str, extra_targets: int = 10):
        self.orch = orchestrator
        self.dir = Path(log_dir) / "demo1"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.token = secrets.token_urlsafe(24)
        (self.dir / "console_token").write_text(self.token)
        self.events_path = self.dir / "disturbance_events.jsonl"
        self.target_count = max(1, int(extra_targets))
        self.app = self._build_app()

    # -------------------------------------------------------------- auth
    def _authorized(self, request: Request) -> bool:
        supplied = request.headers.get("X-Demo-Token") or request.query_params.get("token")
        return supplied is not None and secrets.compare_digest(supplied, self.token)

    # -------------------------------------------------------------- endpoints
    async def index(self, request: Request):
        if not self._authorized(request):
            return HTMLResponse("Unauthorized: supply ?token=... or X-Demo-Token", status_code=401)
        return HTMLResponse(_PAGE.replace("__UAV_COUNT__", str(self.target_count)))

    async def state(self, request: Request):
        if not self._authorized(request):
            return JSONResponse({"error": "unauthorized"}, status_code=401)
        orch = self.orch
        return JSONResponse({
            "mission_phase": getattr(orch, "_mission_phase", "UNKNOWN"),
            "stop_requested": getattr(orch, "_stop_request", None),
            "telemetry": _telemetry_snapshot(orch),
            "disturbances": [r.to_dict() for r in getattr(orch.disturbance_manager, "records", {}).values()],
            "demo1": _demo1_snapshot(orch),
            "wall_time": round(time.time(), 3),
        })

    async def inject(self, request: Request):
        if not self._authorized(request):
            return JSONResponse({"error": "unauthorized"}, status_code=401)
        try:
            body = await request.json()
        except Exception:  # noqa: BLE001
            return JSONResponse({"error": "invalid JSON body"}, status_code=400)
        dtype, target = body.get("type"), body.get("target")
        if not isinstance(dtype, str) or not isinstance(target, str):
            return JSONResponse({"error": "'type' and 'target' are required strings"}, status_code=400)
        params = body.get("params") if isinstance(body.get("params"), dict) else {}
        request_dict = {"event_id": f"CONSOLE_{dtype}_{target}_{int(time.time() * 1000)}",
                        "disturbance_type": dtype, "target": target, "params": params}
        try:
            record = self.orch.inject_disturbance(request_dict)
        except Exception as exc:  # noqa: BLE001  the console must never crash the mission process
            logger.exception("Console injection raised")
            row = {"event_id": request_dict["event_id"], "disturbance_type": dtype, "target": target,
                   "lifecycle_state": "REJECTED", "status": "REJECTED", "error_details": repr(exc)}
            self._log_event(row)
            return JSONResponse(row)
        row = record.to_dict()
        self._log_event(row)
        return JSONResponse(row)

    async def safe_stop(self, request: Request):
        if not self._authorized(request):
            return JSONResponse({"error": "unauthorized"}, status_code=401)
        # The existing abort/RTL path: ends mission progression, staggered recovery follows.
        # Never disarms an airborne vehicle directly and never touches the simulator process.
        already = getattr(self.orch, "_stop_request", None)
        self.orch._request_stop("OPERATOR_SAFE_STOP", "demo1 console")
        row = {"event_id": f"CONSOLE_SAFE_STOP_{int(time.time() * 1000)}", "disturbance_type": "SAFE_STOP",
               "target": "ALL", "lifecycle_state": "COMPLETED" if already is None else "DUPLICATE",
               "status": "SAFE_STOP_REQUESTED", "phase": getattr(self.orch, "_mission_phase", None)}
        self._log_event(row)
        return JSONResponse({"status": "SAFE_STOP_REQUESTED", "phase": row["phase"]})

    def _log_event(self, row: Dict[str, Any]) -> None:
        with self.events_path.open("a", encoding="utf-8") as fh:
            fh.write(json.dumps(row) + "\n")

    async def scenario_export(self, request: Request):
        if not self._authorized(request):
            return JSONResponse({"error": "unauthorized"}, status_code=401)
        records = [r.to_dict() for r in getattr(self.orch.disturbance_manager, "records", {}).values()]
        return JSONResponse({"run_id": getattr(self.orch.disturbance_manager, "run_id", ""), "events": records})

    async def frame(self, request: Request):
        if not self._authorized(request):
            return JSONResponse({"error": "unauthorized"}, status_code=401)
        uav_id = request.path_params["uav_id"]
        ev = getattr(self.orch, "demo1_evidence", None)
        path = ev.latest_frame_path(uav_id) if ev is not None else None
        if path is None:
            return JSONResponse({"error": "no frame yet"}, status_code=404)
        return FileResponse(str(path))

    def _build_app(self) -> Starlette:
        routes = [
            Route("/", self.index, methods=["GET"]),
            Route("/api/state", self.state, methods=["GET"]),
            Route("/api/inject", self.inject, methods=["POST"]),
            Route("/api/safe_stop", self.safe_stop, methods=["POST"]),
            Route("/api/scenario_export", self.scenario_export, methods=["GET"]),
            Route("/demo1/frame/{uav_id}", self.frame, methods=["GET"]),
        ]
        return Starlette(debug=False, routes=routes)


async def start_console(orchestrator: Any, log_dir: str, host: str = "127.0.0.1",
                        port: int = DEFAULT_PORT) -> "tuple[Any, Any, Any]":
    """Returns (DisturbanceConsole, the uvicorn Server, the asyncio Task running it). Binding
    failure (port in use) raises here, before the mission starts, same as any other optional
    subsystem. Caller stops it with stop_console(server, task) at mission end, not task.cancel()
    (a bare cancel leaves uvicorn's lifespan task cancelled mid-flight and it logs a traceback)."""
    import asyncio

    import uvicorn
    console = DisturbanceConsole(orchestrator, log_dir)
    config = uvicorn.Config(console.app, host=host, port=port, log_level="warning")
    server = uvicorn.Server(config)
    task = asyncio.create_task(server.serve())
    for _ in range(100):
        if server.started or task.done():
            break
        await asyncio.sleep(0.05)
    if task.done() and task.exception() is not None:
        raise task.exception()
    return console, server, task


async def stop_console(server: Any, task: Any, timeout_s: float = 5.0) -> None:
    """Ask uvicorn to exit its own serve loop (clean lifespan shutdown) before falling back to a
    cancel, so a normal mission end never logs a spurious CancelledError traceback."""
    import asyncio

    if task.done():
        return
    server.should_exit = True
    try:
        await asyncio.wait_for(task, timeout=timeout_s)
    except asyncio.TimeoutError:
        task.cancel()
    except asyncio.CancelledError:
        pass


_PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>PUSHPAK demo1 console</title>
<style>
body{font-family:monospace;background:#111;color:#ddd;margin:1em}
button{padding:.4em .8em;margin:.2em}
.ev-SCHEDULED{color:#88f}.ev-ACTIVE{color:#fa0}.ev-COMPLETED{color:#6f6}
.ev-REJECTED{color:#f66}.ev-FAILED{color:#f33}
table{border-collapse:collapse}td,th{border:1px solid #444;padding:.2em .5em;font-size:.9em}
.pending{color:#777}
img{max-width:220px;border:1px solid #444}
</style></head><body>
<h2>PUSHPAK demo1 disturbance console</h2>
<div>
UAV: <select id="uav"></select>
<button onclick="inject('UAV_FAILURE',{mode:'sudden'})">Inject UAV failure</button>
<button onclick="inject('COMMS_OUTAGE',{duration_s:20})">Comms outage (20s)</button>
<button onclick="injectLoss()">Packet loss</button>
<input id="loss_pct" type="number" value="30" style="width:4em"> % for
<input id="loss_dur" type="number" value="20" style="width:4em"> s
<button onclick="safeStop()" style="background:#a22;color:#fff">SAFE STOP</button>
</div>
<p class="pending">Wind / GPS / battery / motor degradation: PENDING - requires simulator adapter.</p>
<p class="pending">Comms outage / packet loss act on the mission relay/link layer, not the SITL MAVLink
socket. A real SITL link impairment needs a separate adapter (REQUIRES ADAPTER).</p>
<h3>Telemetry</h3><table id="telemetry"></table>
<h3>Events</h3><table id="events"></table>
<h3>Latest frames</h3><div id="frames"></div>
<h3>Recent detections / ArUco</h3><pre id="recent"></pre>
<script>
const qs = new URLSearchParams(location.search);
const token = qs.get('token') || '';
const N = __UAV_COUNT__;
const sel = document.getElementById('uav');
for (let i = 1; i <= N; i++) { const o = document.createElement('option'); o.value = 'UAV_' + i; o.textContent = 'UAV_' + i; sel.appendChild(o); }

async function api(path, opts) {
  opts = opts || {};
  opts.headers = Object.assign({'X-Demo-Token': token, 'Content-Type': 'application/json'}, opts.headers || {});
  const r = await fetch(path + (path.includes('?') ? '&' : '?') + 'token=' + encodeURIComponent(token), opts);
  return r.json();
}
async function inject(type, params) {
  const r = await api('/api/inject', {method:'POST', body: JSON.stringify({type, target: sel.value, params})});
  alert(type + ' -> ' + r.status + (r.error_details ? (' (' + r.error_details + ')') : ''));
  refresh();
}
function injectLoss() {
  const rate = parseFloat(document.getElementById('loss_pct').value) / 100.0;
  const dur = parseFloat(document.getElementById('loss_dur').value);
  inject('PACKET_LOSS', {rate, duration_s: dur});
}
async function safeStop() {
  const r = await api('/api/safe_stop', {method:'POST'});
  alert('SAFE STOP: ' + JSON.stringify(r));
  refresh();
}
async function refresh() {
  const s = await api('/api/state');
  let t = '<tr><th>UAV</th><th>armed</th><th>mode</th><th>alt</th><th>x</th><th>y</th><th>batt%</th></tr>';
  for (const [u, v] of Object.entries(s.telemetry || {})) {
    t += `<tr><td>${u}</td><td>${v.armed}</td><td>${v.mode}</td><td>${v.altitude_m}</td><td>${v.x_m}</td><td>${v.y_m}</td><td>${v.battery_pct}</td></tr>`;
  }
  document.getElementById('telemetry').innerHTML = t;
  let e = '<tr><th>event</th><th>type</th><th>target</th><th>state</th><th>detail</th></tr>';
  for (const r of (s.disturbances || []).slice(-15)) {
    e += `<tr class="ev-${r.lifecycle_state}"><td>${r.event_id}</td><td>${r.disturbance_type}</td><td>${r.target}</td><td>${r.lifecycle_state}</td><td>${r.error_details||''}</td></tr>`;
  }
  document.getElementById('events').innerHTML = e;
  let f = '';
  for (const u of Object.keys((s.demo1||{}).latest_frames || {})) {
    f += `<div style="display:inline-block;margin:4px"><div>${u}</div><img src="/demo1/frame/${u}?token=${encodeURIComponent(token)}"></div>`;
  }
  document.getElementById('frames').innerHTML = f || '<em>none yet</em>';
  document.getElementById('recent').textContent = JSON.stringify({
    detections: (s.demo1||{}).recent_detections, aruco: (s.demo1||{}).recent_aruco, frames_seen: (s.demo1||{}).frames_seen
  }, null, 1);
}
refresh();
setInterval(refresh, 2000);
</script>
</body></html>
"""
