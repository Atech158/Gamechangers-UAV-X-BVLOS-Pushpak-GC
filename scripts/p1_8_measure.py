#!/usr/bin/env python3
"""Offline P1.8 evidence report. Never import or use this from mission runtime."""
import argparse
import json
import math
import re
from pathlib import Path

import yaml


def number(value):
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def recharge_report(run, record):
    config = record['config']
    turnaround, recharge = number(config.get('turnaround_s')), number(config.get('recharge_full_s'))
    threshold = turnaround + recharge if turnaround is not None and recharge is not None else None
    endurance, reserve, landing = (number(config.get(k)) for k in ('endurance_s', 'reserve_fraction', 'landing_reserve_s'))
    usable = endurance * (1 - reserve) - landing if None not in (endurance, reserve, landing) else None
    # MissionCampaign logs req.sim_now_s immediately before invoking each wave; %.0f rounds it to seconds.
    console = run.parent / 'mission_console.txt'
    starts = {}
    if console.exists():
        for line in console.read_text().splitlines():
            m = re.search(r'Campaign wave (\d+): .*?\(known delivered .*?, sim >= ([0-9]+(?:\.[0-9]+)?) s;', line)
            if m:
                starts[int(m[1])] = float(m[2])
    intervals = []
    waves = record['waves']
    for first, second in zip(waves, waves[1:]):
        if second['index'] != first['index'] + 1:
            continue
        flown_first = set(first.get('vehicles', [])) - set(first.get('not_launched', []))
        flown_second = set(second.get('vehicles', [])) - set(second.get('not_launched', []))
        for vehicle in sorted(flown_first & flown_second):
            landed = number(first.get('sim_end_s'))
            launch = starts.get(second['index'])
            gap = launch - landed if landed is not None and launch is not None and launch >= landed else None
            flown = number(first.get('flown_s', {}).get(vehicle))
            over = flown > usable if flown is not None and usable is not None else None
            # The console start is rounded to whole seconds; do not claim a boundary result within 0.5 s.
            compliant = (True if gap - 0.5 >= threshold else False if gap + 0.5 < threshold else None) if gap is not None and threshold is not None else None
            ready = number(record.get('vehicles', {}).get(vehicle, {}).get('ready_at_sim_s'))
            intervals.append({'vehicle': vehicle, 'wave': first['index'], 'next_wave': second['index'],
                'landed_sim_s': landed, 'landed_sim_s_source': 'measured-from-campaign_record.json wave end proxy' if landed is not None else 'NOT MEASURED',
                'relaunch_sim_s': launch, 'relaunch_sim_s_source': 'measured-from-mission_console.txt wave start proxy, rounded to 1 s' if launch is not None else 'NOT MEASURED',
                'measured_gap_s': gap, 'measured_gap_s_source': 'measured-from-campaign_record.json and mission_console.txt; proxy, rounded start' if gap is not None else 'NOT MEASURED',
                'ready_at_sim_s': ready, 'ready_at_sim_s_source': 'MODELED from campaign_record.json final vehicle state' if ready is not None else 'NOT MEASURED',
                'flown_s': flown, 'flown_s_source': 'measured-from-campaign_record.json' if flown is not None else 'NOT MEASURED',
                'exceeded_usable_charge': over, 'relaunch_after_modeled_wait': compliant, 'comparison_source': 'measured-from-campaign_record.json and mission_console.txt wave proxies versus MODELED wait' if compliant is not None else 'NOT MEASURED',
                'over_usable_relaunch_after_modeled_wait': compliant if over is True else None})
    return {'ready_at_by_vehicle': {name: {'ready_at_sim_s': number(state.get('ready_at_sim_s')),
                    'source': 'MODELED from campaign_record.json final vehicle state' if number(state.get('ready_at_sim_s')) is not None else 'NOT MEASURED'}
                    for name, state in record.get('vehicles', {}).items()},
            'intervals': intervals, 'status': 'MEASURED FROM PROXIES' if any(i['measured_gap_s'] is not None for i in intervals) else 'NOT MEASURED',
            'turnaround_s': turnaround, 'turnaround_s_source': 'MODELED', 'recharge_full_s': recharge,
            'recharge_full_s_source': 'MODELED; EXPERIMENTAL_ASSUMPTION, not official',
            'modeled_wait_s': threshold, 'modeled_wait_s_source': 'MODELED',
            'usable_charge_s': usable, 'usable_charge_s_source': 'MODELED' if usable is not None else 'NOT MEASURED',
            'note': 'Wave end and wave start are proxies, not individual touchdown or arm times; console start is a rounded sim-time lower bound. ready_at is final state, not necessarily the earlier wave readiness. Comparisons concern these proxies only and do not prove actual recharge or exact launch timing. Unknown comparisons are null.'}


def measure(run, params, answer):
    run, answer = Path(run), Path(answer)
    record = json.loads((run / 'campaign_record.json').read_text())
    limit = float(yaml.safe_load(Path(params).read_text())['T_MAX_BATTERY']) * 60
    scene = json.loads(answer.read_text())
    spawns = {}
    for line in (run.parent / 'evidence' / 'late_spawn.log').read_text().splitlines():
        m = re.search(r'LATE_SPAWN site=\S+ id=(\d+) t=([\d.]+)', line)
        if m:
            spawns[int(m[1])] = float(m[2])
    targets, receipts = {}, {}
    for path in run.glob('wave_*/**/reporting_events.jsonl'):
        for line in path.read_text().splitlines():
            event = json.loads(line)
            kind, data = event.get('event'), event
            if kind == 'TargetDetection':
                mid = int(data['marker_id'])
                t = {'marker_id': mid, 'detection_id': data['detection_id'], 'detected_at_s': data['detected_at']['seconds']}
                if mid not in targets or t['detected_at_s'] < targets[mid]['detected_at_s']:
                    targets[mid] = t
            if kind == 'GcsReceipt' and data.get('evidence_received'):
                stamp = data.get('received_at', {})
                value = stamp.get('seconds') if isinstance(stamp, dict) else None
                if value is not None:
                    receipts[data['detection_id']] = value
    for path in run.glob('wave_*/**/*.json'):
        try:
            doc = json.loads(path.read_text())
            det = doc.get('detection_to_gcs', {})
            entries = det.get('targets', {}).get('targets', [])
        except (ValueError, AttributeError):
            continue
        for t in entries:
            mid = int(t['marker_id'])
            old = targets.get(mid)
            if old is None or t['detected_at_s'] < old['detected_at_s']:
                targets[mid] = t
    pois = []
    for site in scene['late_sites']:
        if site['appear_s'] <= 0:
            continue
        mid = int(site['aruco_id']); t = targets.get(mid, {})
        detected = t.get('detected_at_s'); delivered = receipts.get(t.get('detection_id'))
        pois.append({'marker_id': mid, 'appear_s': spawns.get(mid), 'first_detected_s': detected,
                     'delivered_s': delivered, 'latency_s': delivered - detected if delivered is not None and detected is not None else None})
    sorties = []
    for wave in record['waves']:
        for vehicle in wave['vehicles']:
            if vehicle in wave.get('not_launched', []):
                continue
            value = wave.get('flown_s', {}).get(vehicle)
            sorties.append({'wave': wave['index'], 'vehicle': vehicle, 'duration_s': value,
                            'within_battery': value <= limit if value is not None else None})
    return {'T_MAX_BATTERY_s': limit, 'sorties': sorties,
            'recharge': recharge_report(run, record),
            'late_pois': pois, 'landing_disarm': {name: 'UNVERIFIED: inspect per-vehicle landed and disarmed evidence' for name in record['vehicles']},
            'limitations': 'Null means unavailable; campaign wave recovery and modeled ready_at are not individual measured landing or recharge evidence.'}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--campaign-dir', required=True, help='finished mission log root containing campaign_record.json')
    p.add_argument('--params', required=True, help='organizer test/params.yaml (T_MAX_BATTERY in minutes)')
    p.add_argument('--answer-key', required=True, help='scorer-only test scene JSON, offline only')
    a = p.parse_args()
    print(json.dumps(measure(a.campaign_dir, a.params, a.answer_key), indent=2))

if __name__ == '__main__':
    main()
