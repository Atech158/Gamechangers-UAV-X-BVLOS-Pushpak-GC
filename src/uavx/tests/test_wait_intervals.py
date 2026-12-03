import csv
import json
import subprocess
import sys
from pathlib import Path


def test_wait_intervals_cli(tmp_path):
    source = tmp_path / 'l_chain_events.jsonl'
    events = [dict(event='leg_wait', sim_s=t, vehicle='a', peer='b') for t in range(62)]
    events += [dict(event='leg_wait', sim_s=65, vehicle='a', peer='b'),
               dict(event='separation_hold', sim_s=66, vehicles=['a', 'b']),
               dict(event='separation_hold', sim_s=68, vehicles=['a', 'b']),
               dict(event='launch', sim_s=69, vehicle='a')]
    source.write_text(''.join(json.dumps(e) + '\n' for e in events))
    script = Path(__file__).resolve().parents[3] / 'tools/analysis/wait_intervals.py'
    result = subprocess.run([sys.executable, str(script), str(source)], check=True, capture_output=True, text=True)
    with source.with_name('wait_intervals.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    assert '1 longer than 60 s' in result.stdout
    assert [(r['vehicle'], r['kind'], float(r['duration_s'])) for r in rows] == [
        ('a', 'leg_wait', 61), ('a', 'leg_wait', 0),
        ('a', 'separation_hold', 2), ('b', 'separation_hold', 2)]
