#!/usr/bin/env python3
"""Convert L-chain wait events to per-vehicle intervals in simulation time."""
import argparse
import csv
import json
from pathlib import Path

FIELDS = ('vehicle', 'kind', 'peer_reason', 'start_s', 'end_s', 'duration_s')
WAIT_EVENTS = {'leg_wait', 'launch_waiting_reservation', 'launch_waiting_return',
               'reservation_wait', 'separation_hold'}


def is_wait(event):
    return (event in WAIT_EVENTS or
            ('wait' in event and any(part in event for part in ('return', 'fanin', 'fan_in', 'fan-in'))))


def intervals(events):
    """Close an interval on a different event for that vehicle or a gap over 2 s."""
    active = {}
    result = []

    def close(vehicle):
        kind, reason, start, end = active.pop(vehicle)
        result.append(dict(vehicle=vehicle, kind=kind, peer_reason=reason,
                           start_s=start, end_s=end, duration_s=end - start))

    for event in events:
        name = event.get('event', '')
        timestamp = float(event['sim_s'])
        vehicles = event.get('vehicles') or ([event['vehicle']] if event.get('vehicle') else [])
        for vehicle in vehicles:
            if not is_wait(name):
                if vehicle in active:
                    close(vehicle)
                continue
            reason = next((str(event[key]) for key in ('peer', 'reason', 'returning', 'pad', 'kind')
                           if event.get(key) is not None), '')
            current = active.get(vehicle)
            if current and (current[:2] != (name, reason) or timestamp < current[3]
                            or timestamp - current[3] > 2.0):
                close(vehicle)
                current = None
            active[vehicle] = (name, reason, current[2] if current else timestamp, timestamp)
    for vehicle in list(active):
        close(vehicle)
    return sorted(result, key=lambda item: (item['start_s'], item['vehicle']))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='l_chain_events.jsonl (or its containing directory)')
    args = parser.parse_args()
    source = args.input / 'l_chain_events.jsonl' if args.input.is_dir() else args.input
    with source.open(encoding='utf-8') as stream:
        rows = intervals(json.loads(line) for line in stream if line.strip())
    destination = source.with_name('wait_intervals.csv')
    with destination.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    long = [row for row in rows if row['duration_s'] > 60]
    print(f'{len(rows)} intervals; {len(long)} longer than 60 s; wrote {destination}')
    for row in long:
        print(f"{row['vehicle']} {row['kind']} {row['peer_reason']}: "
              f"{row['start_s']:.1f}–{row['end_s']:.1f} s ({row['duration_s']:.1f} s)")


if __name__ == '__main__':
    main()
