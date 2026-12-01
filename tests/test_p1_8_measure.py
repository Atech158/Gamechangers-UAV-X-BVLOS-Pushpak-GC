import json
from scripts.p1_8_measure import measure


def test_finished_run_missing_measurements_are_not_invented(tmp_path):
    run = tmp_path / 'mission'; run.mkdir()
    ev = tmp_path / 'evidence'; ev.mkdir()
    (ev / 'late_spawn.log').write_text('LATE_SPAWN site=2 id=4 t=100.100\n')
    (run / 'campaign_record.json').write_text(json.dumps({'config': {'recharge_full_s': 300}, 'vehicles': {'a': {}, 'b': {}}, 'waves': [{'index': 0, 'vehicles': ['a', 'b'], 'flown_s': {'a': 42}}]}))
    params = tmp_path / 'params.yaml'; params.write_text('T_MAX_BATTERY: 20\n')
    answer = tmp_path / 'answer.json'; answer.write_text(json.dumps({'late_sites': [{'aruco_id': 4, 'appear_s': 100}]}))
    wave = run / 'wave_0'; wave.mkdir()
    (wave / 'reporting_events.jsonl').write_text('\n'.join(json.dumps(e) for e in [{'event': 'TargetDetection', 'marker_id': 4, 'detection_id': 'd', 'detected_at': {'seconds': 105}}, {'event': 'GcsReceipt', 'detection_id': 'd', 'evidence_received': True, 'received_at': {'seconds': 109}}]))
    result = measure(run, params, answer)
    assert result['T_MAX_BATTERY_s'] == 1200
    assert result['sorties'][0]['within_battery'] is True
    assert result['sorties'][1]['duration_s'] is None
    assert result['late_pois'][0]['appear_s'] == 100.1
    assert result['late_pois'][0]['delivered_s'] == 109
    assert result['late_pois'][0]['latency_s'] == 4
    assert result['recharge']['intervals'] == []
    assert all(x.startswith('UNVERIFIED') for x in result['landing_disarm'].values())


def test_two_wave_recharge_from_campaign_console_and_missing_data(tmp_path):
    run = tmp_path / 'mission'; run.mkdir()
    (tmp_path / 'evidence').mkdir()
    (tmp_path / 'evidence' / 'late_spawn.log').write_text('')
    params = tmp_path / 'params.yaml'; params.write_text('T_MAX_BATTERY: 20\n')
    answer = tmp_path / 'answer.json'; answer.write_text('{"late_sites": []}')
    record = {'config': {'turnaround_s': 120, 'recharge_full_s': 300, 'endurance_s': 1200,
                         'reserve_fraction': .25, 'landing_reserve_s': 60},
              'vehicles': {'a': {'ready_at_sim_s': 2100}, 'b': {}},
              'waves': [{'index': 0, 'vehicles': ['a', 'b'], 'sim_end_s': 1000, 'flown_s': {'a': 900}},
                        {'index': 1, 'vehicles': ['a', 'b'], 'sim_end_s': 2000}]}
    (run / 'campaign_record.json').write_text(json.dumps(record))
    console = tmp_path / 'mission_console.txt'
    console.write_text('12:00:00 [INFO] (uavx.mission_campaign) Campaign wave 1: [\'a\', \'b\'] (known delivered [], sim >= 1422 s; ready)\n')
    result = measure(run, params, answer)['recharge']
    a, b = result['intervals']
    assert result['modeled_wait_s'] == 420
    assert (a['landed_sim_s'], a['relaunch_sim_s'], a['measured_gap_s']) == (1000, 1422, 422)
    assert a['over_usable_relaunch_after_modeled_wait'] is True
    assert a['ready_at_sim_s'] == 2100 and a['ready_at_sim_s_source'].startswith('MODELED')
    assert b['exceeded_usable_charge'] is None and b['ready_at_sim_s'] is None
    console.unlink()
    missing = measure(run, params, answer)['recharge']
    assert missing['status'] == 'NOT MEASURED'
    assert all(i['measured_gap_s'] is None and i['relaunch_sim_s_source'] == 'NOT MEASURED' for i in missing['intervals'])
