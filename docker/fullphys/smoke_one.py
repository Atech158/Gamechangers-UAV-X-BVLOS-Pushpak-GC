#!/usr/bin/env python3
"""Single-UAV preflight smoke; sends GCS heartbeats and changes no parameters."""
import json
import math
import signal
import sys
import time


def distance_m(a, b):
    lat1, lon1 = map(math.radians, (a['lat'], a['lon']))
    lat2, lon2 = map(math.radians, (b['lat'], b['lon']))
    return 6371000.0 * math.hypot((lon2 - lon1) * math.cos((lat1 + lat2) / 2), lat2 - lat1)


def evaluate(state):
    failures = []
    for key, label in [('crash_events', 'crash or AngErr status text'), ('ekf_events', 'EKF lane or primary change')]:
        if state.get(key):
            failures.append(label)
    for key, limit, label in [('max_abs_roll_deg', 30, 'roll'), ('max_abs_pitch_deg', 30, 'pitch'),
                              ('pad_distance_m', 2, 'pad distance'), ('final_alt', 0.5, 'final altitude'),
                              ('max_alt', 15, 'maximum altitude')]:
        value = state.get(key)
        if value is None or not isinstance(value, (int, float)) or not math.isfinite(value):
            failures.append(f'{label} unavailable')
        elif value > limit:
            failures.append(f'{label} {value:.2f} exceeds {limit}')
    if not state.get('armed_once'):
        failures.append('not armed')
    if not state.get('reached_alt'):
        failures.append('target altitude not reached')
    if not state.get('disarmed_after_land'):
        failures.append('not disarmed after LAND')
    if state.get('stop_requested'):
        failures.append('interrupted')
    return failures


def main():
    from pymavlink import mavutil

    out = sys.argv[1] if len(sys.argv) > 1 else '/tmp/uavsim_ai05/smoke.json'
    res = {'ok': False, 'events': [], 'crash_events': [], 'ekf_events': [],
           'max_alt': None, 'max_abs_roll_deg': None, 'max_abs_pitch_deg': None,
           'final_alt': None, 'pad_distance_m': None, 'pad_ref': None,
           'final_position': None, 'sim_s': 0.0, 'armed_once': False,
           'reached_alt': False, 'disarmed_after_land': False, 'stop_requested': False}
    def log(*args):
        line = time.strftime('%H:%M:%S') + ' ' + ' '.join(map(str, args))
        print(line, flush=True)
        res['events'].append(line)

    m = None
    try:
        with open('/tmp/uavsim/rescue/manifest.json') as f:
            man = json.load(f)
        v = (man.get('vehicles') or man.get('drones') or [{}])[0]
        ep = v.get('endpoints', {}).get('mavlink', 'tcp:127.0.0.1:5760')
        for key in ('mavlink', 'endpoint', 'mavlink_endpoint'):
            if isinstance(v.get(key), str) and v[key].startswith('tcp'):
                ep = v[key]
        geo = (v.get('spawn') or {}).get('geo') or (v.get('pad') or {}).get('geo')
        if isinstance(geo, (list, tuple)) and len(geo) >= 2:
            res['manifest_pad'] = {'lat': geo[0], 'lon': geo[1]}
        res['endpoint'] = ep
        m = mavutil.mavlink_connection(ep, source_system=250, source_component=190)
        hb = m.wait_heartbeat(timeout=60)
        if hb is None:
            raise RuntimeError('heartbeat timeout')
        sysid = m.target_system
        log('HB sysid', sysid, 'mode', m.flightmode)
        m.mav.request_data_stream_send(sysid, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        for msgid in (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT):
            m.mav.command_long_send(sysid, 1, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msgid, 100000, 0, 0, 0, 0, 0)
        st = {'alt': None, 'position': None, 'armed': bool(hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED), 't': 0.0, 'position_count': 0}
        last_hb = 0.0
        flight_started = False
        flight_ended = False
        def request_land(signum, frame):
            res['stop_requested'] = True
            log('SIGNAL', signum, 'requesting LAND')
            m.set_mode_apm('LAND')
        signal.signal(signal.SIGTERM, request_land)
        signal.signal(signal.SIGINT, request_land)
        def pump(sec):
            nonlocal last_hb, flight_started, flight_ended
            end = time.monotonic() + sec
            while time.monotonic() < end:
                if time.monotonic() - last_hb > 0.5:
                    m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                    last_hb = time.monotonic()
                msg = m.recv_match(blocking=True, timeout=0.05)
                if msg is None or msg.get_srcSystem() != sysid:
                    continue
                ty = msg.get_type()
                if ty == 'GLOBAL_POSITION_INT':
                    st.update(alt=msg.relative_alt / 1000.0, t=msg.time_boot_ms / 1000.0,
                              position={'lat': msg.lat / 1e7, 'lon': msg.lon / 1e7})
                    st['position_count'] += 1
                    res['max_alt'] = max(res['max_alt'] if res['max_alt'] is not None else st['alt'], st['alt'])
                elif ty == 'ATTITUDE':
                    for axis in ('roll', 'pitch'):
                        key = 'max_abs_' + axis + '_deg'
                        value = abs(math.degrees(getattr(msg, axis)))
                        res[key] = max(res[key] if res[key] is not None else value, value)
                elif ty == 'HEARTBEAT' and msg.get_srcComponent() == 1:
                    st['armed'] = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    if st['armed']:
                        flight_started = True
                        res['armed_once'] = True
                    elif res['armed_once']:
                        flight_ended = True
                elif ty == 'STATUSTEXT':
                    text = str(msg.text)
                    log('STATUSTEXT', text)
                    lower = text.lower()
                    if 'crash' in lower or 'angerr' in lower:
                        res['crash_events'].append(text)
                    if flight_started and not flight_ended and ('lane switch' in lower or 'ekf primary changed' in lower):
                        res['ekf_events'].append(text)
        def wait(pred, sec, stop_on_signal=True):
            end = time.monotonic() + sec
            while time.monotonic() < end:
                pump(0.2)
                if pred(): return True
                if stop_on_signal and res['stop_requested']: return False
            return False
        pump(2)
        m.set_mode_apm('GUIDED')
        pump(2)
        t0 = st['t']
        res['pad_ref'] = st['position']
        if res['pad_ref'] is None or st['armed']:
            raise RuntimeError('pre-arm pad position unavailable or vehicle already armed')
        for _ in range(10):
            if res['stop_requested']: break
            flight_started = True
            m.mav.command_long_send(sysid, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
            if wait(lambda: st['armed'], 5): break
        log('armed', st['armed'])
        if st['armed']:
            if not res['stop_requested']:
                m.mav.command_long_send(sysid, 1, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 0, 10.0)
                res['reached_alt'] = wait(lambda: (st['alt'] or 0) > 9.0, 60)
                log('reached_alt', res['reached_alt'], st['alt'])
                hover_start = st['t']
                wait(lambda: st['t'] - hover_start >= 10.0, 40)
                log('hover_done alt', st['alt'])
            m.set_mode_apm('LAND')
            res['disarmed_after_land'] = wait(lambda: not st['armed'], 120, stop_on_signal=False)
            position_count = st['position_count']
            fresh_final = wait(lambda: st['position_count'] > position_count, 3, stop_on_signal=False)
            if not fresh_final:
                st['alt'] = None
                st['position'] = None
            log('disarmed_after_land', res['disarmed_after_land'], 'alt', st['alt'])
        res['sim_s'] = st['t'] - t0
        res['final_alt'] = st['alt'] if res['disarmed_after_land'] else None
        res['final_position'] = st['position'] if res['disarmed_after_land'] else None
        if res['pad_ref'] and res['final_position']:
            res['pad_distance_m'] = distance_m(res['pad_ref'], res['final_position'])
            if 'manifest_pad' in res:
                res['manifest_pad_distance_m'] = distance_m(res['manifest_pad'], res['final_position'])
    except Exception as exc:
        log('ERROR', repr(exc))
        res['error'] = str(exc)
        if m is not None:
            try: m.set_mode_apm('LAND')
            except Exception: pass
    res['failures'] = evaluate(res)
    if 'error' in res:
        res['failures'].append('smoke error: ' + res['error'])
    res['ok'] = not res['failures']
    log('SMOKE_OK' if res['ok'] else 'SMOKE_FAIL', 'max_alt', res['max_alt'], 'sim_s', round(res['sim_s'], 1))
    with open(out, 'w') as f:
        json.dump(res, f, indent=1, allow_nan=False)
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
