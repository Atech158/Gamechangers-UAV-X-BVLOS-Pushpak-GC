from pathlib import Path

import pytest
import yaml

from scripts.run_mission_campaign import campaign_config
from uavx.competition import (apply_evaluation_params, evaluation_params_path,
                              load_evaluation_params, CompetitionConfigError)
from uavx.config import load_mission_config
from uavx.relay.relay_manager import RelayManager
from uavx.reporting.link import ReportLinkConfig


def test_official_range_matches_mission_and_profile():
    params = load_evaluation_params(Path("~/meity_grand_challenge/test/params.yaml").expanduser())
    mission = load_mission_config()
    profile = yaml.safe_load(Path('config/competition_constraints.yaml').read_text())
    assert params.r_comm_m == mission.comms.max_range_m == mission.gcs.comm_range_m == profile['radio_range_m'] == 100


def test_fresh_evaluation_values_flow_to_consumers(tmp_path):
    path = tmp_path / 'params.yaml'
    path.write_text('R_COMM: 75\nR_SAFE: 25\nT_MAX_BATTERY: 15\n')
    mission = load_mission_config()
    apply_evaluation_params(load_evaluation_params(path), mission)
    assert mission.comms.max_range_m == 75
    assert mission.gcs.comm_range_m == 100  # Direct GCS range remains independently configured.
    assert mission.safety.min_separation_m == 25
    assert mission.safety.battery.uav_max_flight_time_s == 900
    assert RelayManager(mission).max_comm_range_m == 75
    assert ReportLinkConfig(max_range_m=float(mission.comms.max_range_m)).max_range_m == 75
    assert campaign_config('', mission).endurance_s == 900
    path.write_text('R_COMM: 60\nR_SAFE: 25\nT_MAX_BATTERY: 15\n')
    apply_evaluation_params(load_evaluation_params(path), mission)
    assert mission.comms.max_range_m == RelayManager(mission).max_comm_range_m == 60


def test_evaluation_path_precedence_and_invalid_yaml(tmp_path, monkeypatch):
    monkeypatch.setenv('PUSHPAK_EVAL_PARAMS', str(tmp_path / 'env'))
    assert evaluation_params_path() == tmp_path / 'env'
    assert evaluation_params_path(str(tmp_path / 'cli')) == tmp_path / 'cli'
    path = tmp_path / 'bad'
    path.write_text('R_COMM: [')
    with pytest.raises(CompetitionConfigError, match='invalid evaluation YAML'):
        load_evaluation_params(path)
