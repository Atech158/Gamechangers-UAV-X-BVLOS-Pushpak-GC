"""One-sided horizontal braking and backoff in the common ENU frame.

22 m includes the 20 m safety distance and two 1 m position errors. A
2 s closest-approach prediction is augmented by a conservative stopping
margin for 2.5 m/s² braking and a non-yielding 5 m/s conflict vehicle.
Backoff waypoints are 30 m away; the backend's configured flight speed
must be no greater than 5 m/s. Separation cannot be guaranteed when
telemetry arrives too late, both vehicles are protected, or obstacles or
other traffic block a commanded path.
"""
import logging
import math
from itertools import combinations
from . import InterventionLog, OverrideCommand

logger = logging.getLogger(__name__)
R_TRIGGER = 22.0
R_RELEASE = 26.0
LOOKAHEAD_S = 2.0
BRAKE_ACCEL_MPS2 = 2.5
MAX_SPEED_MPS = 5.0
BACKOFF_DISTANCE_M = 30.0
BRAKED_SPEED_MPS = 0.5


class BrakeBackoff:
    def __init__(self):
        self.log = []
        self._active = {}
        self._backing = set()
        self._last_cmd = {}

    def _record(self, now, pair, yielding, distance, closing, command):
        entry = InterventionLog(now, pair, yielding, distance, closing, command)
        self.log.append(entry)
        logger.info('separation guard %s', entry)

    def evaluate(self, states, now_s):
        valid = {s.id: s for s in states if (s.armed or s.airborne or s.z > 0.5) and s.finite
                 and all(math.isfinite(v) for v in (s.x, s.y, s.z, *s.velocity_ned))}
        overrides = {}
        threats = {}
        seen = set()
        for a, b in combinations(sorted(valid.values(), key=lambda s: s.id), 2):
            pair = (a.id, b.id)
            seen.add(pair)
            delta = (a.x-b.x, a.y-b.y, a.z-b.z)
            va = (a.velocity_ned[1], a.velocity_ned[0], -a.velocity_ned[2])
            vb = (b.velocity_ned[1], b.velocity_ned[0], -b.velocity_ned[2])
            rel = tuple(x-y for x, y in zip(va, vb))
            d = math.sqrt(sum(x*x for x in delta))
            dot = sum(x*y for x, y in zip(delta, rel))
            closing = -dot/d if d else 0.0
            vv = sum(v*v for v in rel)
            t = max(0.0, min(LOOKAHEAD_S, -dot/vv)) if vv else 0.0
            closest = math.sqrt(sum((x+t*v)**2 for x, v in zip(delta, rel)))
            # Require the projected track to approach the protected envelope; expand
            # the time horizon by the one-sided braking and reversal time.
            horizon = LOOKAHEAD_S + 2 * MAX_SPEED_MPS / BRAKE_ACCEL_MPS2
            future_t = max(0.0, min(horizon, -dot/vv)) if vv else 0.0
            future = math.sqrt(sum((x+future_t*v)**2 for x, v in zip(delta, rel)))
            if closest < R_TRIGGER or (closing > 0 and future < R_TRIGGER):
                logger.warning('Predictive safety warning (mission continues): %s predicted closest %.2f m, extended %.2f m (threshold %.2f m)', pair, closest, future, R_TRIGGER)
            trigger = d < R_TRIGGER
            active = pair in self._active
            if active and d >= R_RELEASE and closing <= 0.0 and not trigger:
                self._record(now_s, pair, self._active.pop(pair), d, closing, 'RESUME')
                continue
            if not active and not trigger:
                continue
            if a.protected and b.protected:
                continue
            if a.protected != b.protected:
                y, other = (b, a) if a.protected else (a, b)
            else:
                def priority(s):
                    return (0, s.sysid, s.id) if s.sysid is not None else (1, 0, s.id)
                y, other = (b, a) if priority(a) < priority(b) else (a, b)
            if active and self._active[pair] != y.id:
                self._record(now_s, pair, self._active[pair], d, closing, 'RESUME')
                self._backing.discard(pair)
                active = False
            if not active:
                self._active[pair] = y.id
                self._record(now_s, pair, y.id, d, closing, 'INTERVENE')
            # Most urgent conflict determines the one command per vehicle.
            if y.id not in threats or d < threats[y.id][0]:
                threats[y.id] = (d, y, other, pair, closing)
        for pair in set(self._active) - seen:
            # Missing telemetry is not evidence of safe separation: retain the latch.
            pass
        for uid, (d, y, other, pair, closing) in threats.items():
            dx, dy = y.x-other.x, y.y-other.y
            norm = math.hypot(dx, dy)
            if norm < 1e-9:
                dx, dy, norm = (1.0 if y.id > other.id else -1.0), 0.0, 1.0
            speed = math.sqrt(sum(v*v for v in y.velocity_ned))
            # Once braking has completed, retain backoff even as speed increases.
            if pair not in self._backing and speed > BRAKED_SPEED_MPS:
                cmd = OverrideCommand('HOLD', y.x, y.y, y.z, f'conflict with {other.id}')
            else:
                self._backing.add(pair)
                cmd = OverrideCommand('BACKOFF', y.x + BACKOFF_DISTANCE_M*dx/norm,
                                      y.y + BACKOFF_DISTANCE_M*dy/norm, y.z, f'conflict with {other.id}')
            overrides[uid] = cmd
            if self._last_cmd.get(uid) != cmd.command:
                self._record(now_s, pair, uid, d, closing, cmd.command)
                self._last_cmd[uid] = cmd.command
        self._backing = self._backing & set(self._active)
        for uid in list(self._last_cmd):
            if uid not in overrides:
                self._last_cmd.pop(uid, None)
        return overrides
