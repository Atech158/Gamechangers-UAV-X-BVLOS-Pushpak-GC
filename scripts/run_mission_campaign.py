#!/usr/bin/env python3
"""
Phase 2H-4: run a multi-wave mission campaign (src/uavx/mission_campaign.py). IMPLEMENTED / UNTESTED: never executed.

Each wave is ONE complete hardened mission run of SwarmOrchestrator, built exactly like scripts/run_swarm_mission.py
builds a run (same config loader, same evaluation-parameter application, same manifest binding), with:
  * flight_backend.uavsim_vehicles = the wave's explicit vehicle names (the hardened fleet path),
  * known_reported_marker_ids = markers the GCS already holds with verified evidence,
  * its own log directory <log-root>/wave_<k>/.
Waves never overlap. A wave whose recovery is not CONFIRMED_LANDED_DISARMED stops the campaign: no further launch.

Between waves, sim time (for recharge waits) comes from a PASSIVE probe: it listens for SYSTEM_TIME on one vehicle's
manifest MAVLink endpoint for a few seconds and sends nothing.

usage:
  run_mission_campaign.py --config config/uavsim_2uav_search_relay.yaml --campaign config/campaign_default.yaml \
      --uavsim-manifest /tmp/uavsim/rescue/manifest.json --log-root logs/campaign_<RUN_ID> \
      [--evaluation-params ~/meity_grand_challenge/test/params.yaml]
"""
from __future__ import annotations

import argparse
import asyncio
import copy
import json
import logging
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import yaml  # noqa: E402

from uavx.config import load_mission_config  # noqa: E402
from uavx.flight.uavsim_binding import load_uavsim_manifest, parse_vehicle_selection, select_uavsim_vehicles  # noqa: E402
from uavx.flight.search_sweep import SearchSweep  # noqa: E402
from uavx.mission_campaign import (CampaignConfig, CampaignResumeError, MissionCampaign, WaveRequest,  # noqa: E402
                                   WaveResult, resume_campaign, wave_result_from_summary)
from uavx.swarm_orchestrator import SwarmOrchestrator  # noqa: E402

logging.basicConfig(level=logging.INFO, format="%(asctime)s [%(levelname)s] (%(name)s) %(message)s", datefmt="%H:%M:%S")
logger = logging.getLogger("MissionCampaign")


def campaign_config(path: str, mission_cfg) -> CampaignConfig:
    raw = yaml.safe_load(open(path)) if path else {}
    raw = dict((raw or {}).get("campaign", raw or {}))
    end = float(mission_cfg.safety.battery.uav_max_flight_time_s)       # T_MAX_BATTERY after evaluation params
    if "endurance_s" in raw and float(raw["endurance_s"]) > end:
        raise ValueError(f"campaign endurance_s {raw['endurance_s']} exceeds the mission endurance {end} s")
    raw.setdefault("endurance_s", end)
    sweep = mission_cfg.flight_backend.search_sweep or {}
    for k_c, k_s in (("reserve_fraction", "endurance_reserve_fraction"), ("landing_reserve_s", "landing_reserve_sim_s")):
        if k_s in sweep:
            if k_c in raw and float(raw[k_c]) < float(sweep[k_s]):
                raise ValueError(f"campaign {k_c} is looser than the search profile's {k_s}")
            raw.setdefault(k_c, float(sweep[k_s]))
    return CampaignConfig.from_dict(raw)


def passive_sim_now(endpoint: str, timeout_s: float = 5.0):
    """Lower bound on world sim time from one vehicle's SYSTEM_TIME.time_boot_ms. Listens only; never transmits."""
    async def probe():
        def _listen():
            from pymavlink import mavutil
            conn = mavutil.mavlink_connection(endpoint, source_system=255, source_component=192)
            try:
                m = conn.recv_match(type="SYSTEM_TIME", blocking=True, timeout=timeout_s)
                return None if m is None else m.time_boot_ms / 1000.0
            finally:
                conn.close()
        return await asyncio.get_running_loop().run_in_executor(None, _listen)
    return probe


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="UAV-X multi-wave mission campaign (Phase 2H-4)")
    ap.add_argument("--config", required=True)
    ap.add_argument("--campaign", default="", help="YAML with campaign settings (optionally under a 'campaign' key)")
    ap.add_argument("--uavsim-manifest", required=True)
    ap.add_argument("--log-root", required=True)
    ap.add_argument("--evaluation-params", default=None)
    ap.add_argument("--wave-duration", type=float, default=None, help="max_duration_s per wave (default: config)")
    ap.add_argument("--resume", action="store_true",
                    help="Continue from <log-root>/campaign_record.json after a restart. Refused if the record is corrupt, "
                         "ended unsafe or inconsistent, or its last wave did not recover safely. Never automatic.")
    a = ap.parse_args(argv)

    base = load_mission_config(a.config)
    from uavx.competition import (apply_evaluation_params, clarification_findings,
                                  evaluation_params_path, load_evaluation_params)
    params_path = evaluation_params_path(a.evaluation_params or base.evaluation_params_path)
    try:
        params = load_evaluation_params(params_path)
        logger.info("Evaluation parameters from %s: %s", params_path, params)
        for finding in apply_evaluation_params(params, base) + clarification_findings(params):
            logger.warning("Evaluation parameters: %s", finding)
    except (OSError, ValueError) as e:
        logger.error("Failed to load evaluation parameters from %s: %s. Nothing was started.", params_path, e)
        return 2
    if not base.flight_backend.search_sweep or base.flight_backend.uavsim_vehicles is None:
        logger.error("A campaign needs the hardened search profile (flight_backend.search_sweep + uavsim_vehicles)")
        return 2
    cfg = campaign_config(a.campaign, base)
    manifest = load_uavsim_manifest(a.uavsim_manifest)
    fleet = select_uavsim_vehicles(manifest, parse_vehicle_selection(base.flight_backend.uavsim_vehicles))
    if len(fleet) > 1 and not (base.flight_backend.fleet_safety or {}).get("enforce_min_separation"):
        logger.error("Refused: the 20 m rule holds whenever two UAVs are airborne; several vehicles need "
                     "fleet_safety.enforce_min_separation")
        return 2
    endpoints = {v.name: v.mavlink_endpoint for v in fleet}            # UAVSimVehicle.mavlink_endpoint, e.g. udp:127.0.0.1:14650
    log_root = Path(a.log_root)

    async def run_wave(req: WaveRequest) -> WaveResult:
        wave_cfg = copy.deepcopy(base)
        wave_cfg.flight_backend.uavsim_vehicles = ",".join(req.vehicles)
        # Phase 1.9 campaign fix: ONLY a multi-wave campaign may drop a searcher the endurance budget trims to
        # zero lanes from a wave before flight (see SearchSweep.drop_laneless_searchers); it stays eligible for
        # the next WaveRequest. A single hardened mission run (scripts/run_swarm_mission.py, the harness's other
        # scenarios) never sets this, so their "every requested vehicle participates" behaviour is unchanged.
        wave_cfg.flight_backend.search_sweep = dict(wave_cfg.flight_backend.search_sweep or {},
                                                    drop_laneless_searchers=1.0)
        orch = SwarmOrchestrator(config=wave_cfg, sim_mode="sitl", custom_log_dir=str(log_root / f"wave_{req.index}"),
                                 flight_backend="ardupilot", uavsim_manifest=a.uavsim_manifest,
                                 uavsim_vehicles=",".join(req.vehicles),
                                 known_reported_marker_ids=req.known_reported_marker_ids,
                                 coverage_history=req.coverage_history, launch_headings=req.launch_headings,
                                 unverified_candidates=req.unverified_candidates)
        summary = await orch.run(max_duration_s=a.wave_duration)
        return wave_result_from_summary(summary, req.vehicles)

    probe_ep = next((e for e in endpoints.values() if e), None)
    extent = SearchSweep.from_dict(base.flight_backend.search_sweep).area(getattr(manifest, "roi", None))
    common = dict(sim_now=passive_sim_now(probe_ep) if probe_ep else None,
                  record_path=log_root / "campaign_record.json", search_extent=extent)
    fleet_ids = [(v.name, int(v.sysid)) for v in fleet]
    if a.resume:
        try:
            campaign = resume_campaign(log_root / "campaign_record.json", cfg, fleet_ids, run_wave, **common)
        except CampaignResumeError as exc:
            logger.error("Resume refused: %s", exc)
            return 3
        logger.warning("Resuming campaign after wave %d (operator-requested)", len(campaign.state.waves) - 1)
    else:
        if (log_root / "campaign_record.json").exists():
            logger.error("%s exists: use --resume or a new --log-root (never overwrite a campaign record)",
                         log_root / "campaign_record.json")
            return 3
        campaign = MissionCampaign(cfg, fleet_ids, run_wave, **common)
    record = asyncio.run(campaign.run())
    print(json.dumps({k: record[k] for k in ("verdict", "detail", "delivered_marker_ids", "missing_marker_ids")},
                     indent=1))
    return 0 if record["verdict"] == "COMPLETE" else 1


if __name__ == "__main__":
    sys.exit(main())
