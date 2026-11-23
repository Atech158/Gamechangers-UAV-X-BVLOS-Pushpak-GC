"""
Phase 2H-6: report-network connectivity monitoring and relay recovery decisions (pure logic, no I/O).
STATUS: IMPLEMENTED / UNTESTED (development-only mode, 2026-11-22).

Scope: the competition's 100 m radio range (organizer clarification) applies to the TARGET-REPORT network, the same
range ReportLink enforces. UAVSim's MAVLink control link works at any distance, so this monitor never treats a
disconnected vehicle as uncontrollable: disconnection delays reports (store and carry), it does not endanger flight.
Vehicle failure stays the job of the existing fleet safety layer (isolation); this module only observes it.

Per tick it is given each vehicle's latest position, telemetry age, role, station (relays) and whether mission guidance
still applies, and it derives:
  * per-vehicle link state: CONNECTED (a multi-hop route to the GCS over fresh vehicles within range),
    DISCONNECTED, TELEMETRY_STALE (age > stale_s: transient, position not trusted), TELEMETRY_LOST (stale for longer
    than lost_confirm_s: confirmed), INACTIVE (withdrawn from guidance: isolated, suspended, recovered);
  * relay state: ON_STATION, OFF_STATION (more than station_tolerance_m from its station), FAILED (isolated, telemetry
    age >= lost_confirm_s, or guidance suspended without a break for suspend_confirm_s). A suspension is revocable (the
    failsafe layer clears it), so a brief one never changes the relay verdict; isolation is permanent and fails at once;
  * events only on state CHANGES (no repeated alarms, no duplicate recovery triggers);
  * relay recovery (policy, default "none"): for a FAILED relay, recommend reassigning the nearest eligible searcher
    to the station, never leaving fewer than min_searchers searching, at most once per station.
It recommends; the orchestrator decides and acts through its existing command gate.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Dict, List, Mapping, Optional, Tuple

XYZ = Tuple[float, float, float]
GCS_NODE = "__GCS__"


@dataclass(frozen=True)
class ConnectivityConfig:
    range_m: float = 100.0                 # report radio range (clarified 100 m); pass comms.max_range_m
    stale_s: float = 5.0                   # telemetry older than this: position not trusted (LINK_FRESH_WALL_S)
    lost_confirm_s: float = 15.0           # stale this long: confirmed loss, not a transient
    suspend_confirm_s: float = 15.0        # guidance suspended this long (sim s, unbroken): the relay has failed
    station_tolerance_m: float = 10.0      # relay further than this from its station is OFF_STATION
    relay_replacement: str = "none"        # "none" | "nearest_searcher"
    min_searchers: int = 1                 # replacement never leaves fewer searchers than this

    @classmethod
    def from_dict(cls, raw: Optional[Mapping[str, Any]], range_m: float) -> "ConnectivityConfig":
        kw: Dict[str, Any] = {"range_m": float(range_m)}
        for k, v in (raw or {}).items():
            if k not in cls.__dataclass_fields__ or k == "range_m":
                raise ValueError(f"Unknown connectivity setting {k!r} (range_m comes from comms.max_range_m)")
            kw[k] = v if k == "relay_replacement" else (int(v) if k == "min_searchers" else float(v))
        c = cls(**kw)
        if c.range_m <= 0 or c.stale_s <= 0 or c.lost_confirm_s < c.stale_s or c.station_tolerance_m <= 0:
            raise ValueError("connectivity range, stale_s and station tolerance must be positive; lost_confirm_s >= stale_s")
        if not (math.isfinite(c.suspend_confirm_s) and c.suspend_confirm_s > 0):
            raise ValueError("connectivity suspend_confirm_s must be positive and finite")
        if c.relay_replacement not in ("none", "nearest_searcher") or c.min_searchers < 0:
            raise ValueError("relay_replacement must be 'none' or 'nearest_searcher'; min_searchers >= 0")
        return c


@dataclass
class VehicleSample:
    position: Optional[XYZ]                # local ENU + relative altitude; None if never known
    telemetry_age_s: float                 # wall seconds since the last position update
    role: str                              # "relay" | "searcher"
    active: bool                           # mission guidance still applies (not isolated / suspended)
    station: Optional[XYZ] = None          # relays: the planned station
    suspended: bool = False                # with active=False: revocable suspension (False = permanent withdrawal)


@dataclass
class Event:
    t_s: float
    vehicle: str
    kind: str                              # LINK | RELAY | RECOVERY
    state: str
    detail: str = ""


@dataclass
class _Track:
    link: Optional[str] = None
    relay: Optional[str] = None
    connected_s: float = 0.0
    disconnected_s: float = 0.0
    longest_disconnected_s: float = 0.0
    current_disconnected_s: float = 0.0
    suspended_since: Optional[float] = None   # tick time at which the current unbroken suspension was first seen


class ConnectivityMonitor:
    def __init__(self, cfg: ConnectivityConfig, gcs: XYZ):
        self.cfg, self.gcs = cfg, tuple(float(v) for v in gcs)
        self.tracks: Dict[str, _Track] = {}
        self.events: List[Event] = []
        self.recovered_stations: Dict[int, str] = {}      # station index -> replacement vehicle (once per station)
        self._last_t: Optional[float] = None

    # ------------------------------------------------------------------ graph
    def connected_set(self, samples: Mapping[str, VehicleSample]) -> set:
        """Vehicles with a multi-hop route to the GCS. Only fresh, active vehicles with a position relay or connect."""
        nodes = {GCS_NODE: self.gcs}
        for n, s in samples.items():
            if s.active and s.position is not None and s.telemetry_age_s <= self.cfg.stale_s:
                nodes[n] = s.position
        seen, q = {GCS_NODE}, deque([GCS_NODE])
        while q:
            a = q.popleft()
            for b, pb in nodes.items():
                if b not in seen and math.dist(nodes[a], pb) <= self.cfg.range_m:
                    seen.add(b)
                    q.append(b)
        seen.discard(GCS_NODE)
        return seen

    # ------------------------------------------------------------------ tick
    def update(self, t_s: float, samples: Mapping[str, VehicleSample]) -> List[Event]:
        cfg, out = self.cfg, []
        dt = 0.0 if self._last_t is None else max(0.0, t_s - self._last_t)
        self._last_t = t_s
        conn = self.connected_set(samples)
        for name, s in samples.items():
            tr = self.tracks.setdefault(name, _Track())
            if not s.active:
                link = "INACTIVE"
            elif s.position is None or s.telemetry_age_s > cfg.stale_s:
                # Both thresholds are on the telemetry AGE (wall seconds); never mixed with the sim-time tick t_s.
                link = "TELEMETRY_LOST" if s.telemetry_age_s >= cfg.lost_confirm_s else "TELEMETRY_STALE"
            else:
                link = "CONNECTED" if name in conn else "DISCONNECTED"
            # time accounting (only for trusted states)
            if link == "CONNECTED":
                tr.connected_s += dt
                tr.current_disconnected_s = 0.0
            elif link == "DISCONNECTED":
                tr.disconnected_s += dt
                tr.current_disconnected_s += dt
                tr.longest_disconnected_s = max(tr.longest_disconnected_s, tr.current_disconnected_s)
            if link != tr.link:
                out.append(Event(round(t_s, 2), name, "LINK", link,
                                 f"telemetry age {s.telemetry_age_s:.1f} s" if "TELEMETRY" in link else ""))
                tr.link = link
            if s.active or not s.suspended:
                tr.suspended_since = None
            elif tr.suspended_since is None:
                tr.suspended_since = t_s
            if s.role == "relay":
                unconfirmed = (tr.suspended_since is not None and s.telemetry_age_s < cfg.lost_confirm_s
                               and t_s - tr.suspended_since < cfg.suspend_confirm_s)
                if unconfirmed:
                    relay = tr.relay or "UNKNOWN"          # revocable and brief: not a failure yet
                elif link in ("INACTIVE", "TELEMETRY_LOST"):
                    relay = "FAILED"
                elif link == "TELEMETRY_STALE" or s.position is None or s.station is None:
                    relay = tr.relay or "UNKNOWN"          # do not change the relay verdict on a transient
                else:
                    off = math.dist(s.position[:2], s.station[:2])
                    relay = "ON_STATION" if off <= cfg.station_tolerance_m else "OFF_STATION"
                if relay != tr.relay:
                    out.append(Event(round(t_s, 2), name, "RELAY", relay))
                    tr.relay = relay
        self.events.extend(out)
        return out

    # ------------------------------------------------------------------ recovery
    def relay_recovery(self, t_s: float, samples: Mapping[str, VehicleSample],
                       station_of: Mapping[str, int], searching: List[str]) -> List[Tuple[str, int, str]]:
        """
        Recommendations (replacement vehicle, station index, failed relay) for FAILED relays, policy permitting.
        Each station is recovered at most once; a replacement must be an active searcher with fresh telemetry, and
        at least min_searchers must remain searching. Nearest to the station first, then name.
        """
        if self.cfg.relay_replacement == "none":
            return []
        recs: List[Tuple[str, int, str]] = []
        pool = [n for n in searching if samples.get(n) and samples[n].active and samples[n].position is not None
                and samples[n].telemetry_age_s <= self.cfg.stale_s]
        remaining = len(searching)
        for relay, idx in sorted(station_of.items(), key=lambda kv: kv[1]):
            if idx in self.recovered_stations or self.tracks.get(relay, _Track()).relay != "FAILED":
                continue
            st = samples.get(relay).station if samples.get(relay) else None
            if st is None or remaining - 1 < self.cfg.min_searchers or not pool:
                continue
            best = min(pool, key=lambda n: (math.dist(samples[n].position[:2], st[:2]), n))
            pool.remove(best)
            remaining -= 1
            self.recovered_stations[idx] = best
            ev = Event(round(t_s, 2), best, "RECOVERY", "REASSIGNED_TO_RELAY", f"station {idx} replacing {relay}")
            self.events.append(ev)
            recs.append((best, idx, relay))
        return recs

    def summary(self) -> Dict[str, Any]:
        return {"range_m": self.cfg.range_m, "relay_replacement": self.cfg.relay_replacement,
                "vehicles": {n: {"link": t.link, "relay": t.relay, "connected_s": round(t.connected_s, 1),
                                 "disconnected_s": round(t.disconnected_s, 1),
                                 "longest_disconnected_s": round(t.longest_disconnected_s, 1)}
                             for n, t in sorted(self.tracks.items())},
                "recovered_stations": {str(k): v for k, v in self.recovered_stations.items()},
                "events": [e.__dict__ for e in self.events[-500:]], "events_total": len(self.events)}
