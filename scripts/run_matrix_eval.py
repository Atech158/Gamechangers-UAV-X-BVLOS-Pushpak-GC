#!/usr/bin/env python3
"""
Batch Benchmark Matrix Evaluation Runner (Phase 4).
Sweeps across worlds (open_field, urban_canyon, mountain_pass) and fault scenarios
(baseline, relay_failure, rf_jamming_zone), automating sequential SITL launch/teardown,
aggregating scorecards into CSV & JSON, and triggering publication plot generation.
"""

import argparse
import csv
import json
import logging
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Any

project_root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(project_root / "src"))

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] (MatrixEval) %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("MatrixEval")

ALL_WORLDS = ["open_field", "urban_canyon", "mountain_pass"]
ALL_SCENARIOS = ["baseline", "relay_failure", "rf_jamming_zone"]


def stop_sitl_processes():
    """Ensure all lingering PX4 SITL and Gazebo instances are terminated."""
    stop_script = project_root / "scripts" / "stop_multi_px4_sitl.sh"
    if stop_script.exists():
        subprocess.run(["bash", str(stop_script)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.run(["killall", "-9", "mavsdk_server", "px4", "gz-sim-main"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2.0)


def start_sitl_simulation(world_name: str, num_uavs: int = 3) -> bool:
    """Launch multi-UAV PX4 SITL and wait for Gazebo Sim world readiness."""
    logger.info("Starting SITL simulation (world: %s, vehicles: %d)...", world_name, num_uavs)
    launch_script = project_root / "scripts" / "launch_multi_px4_sitl.sh"
    env = os.environ.copy()
    env["WORLD_NAME"] = world_name
    env["HEADLESS"] = "1"

    proc = subprocess.Popen(
        ["bash", str(launch_script), str(num_uavs)],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    try:
        stdout, _ = proc.communicate(timeout=45.0)
        ready = "Swarm simulation active!" in stdout or "MAVLink UDP ports:" in stdout
    except subprocess.TimeoutExpired:
        proc.kill()
        ready = False

    time.sleep(3.0)  # Stabilize ports
    return ready


def run_mission_evaluation(
    world_name: str,
    scenario_name: str,
    duration_s: float,
    sim_mode: str,
    is_quick: bool,
    python_bin: str,
) -> Optional[Dict[str, Any]]:
    """Execute a single mission evaluation run and parse resulting metrics."""
    logger.info("--- Executing Matrix Cell: World='%s' | Scenario='%s' ---", world_name, scenario_name)
    runner_script = project_root / "scripts" / "run_swarm_mission.py"

    scenario_arg = "none" if scenario_name.lower() in ("baseline", "none") else scenario_name

    cmd = [
        python_bin,
        str(runner_script),
        "--sim-mode", sim_mode,
        "--num-uavs", "3",
        "--duration", str(duration_s),
        "--world", world_name,
        "--fault-scenario", scenario_arg,
    ]
    if is_quick:
        cmd.append("--smoke-test")

    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        logger.error("Mission runner exited with non-zero code %d", res.returncode)
        logger.error("Runner stderr: %s", res.stderr[-500:] if res.stderr else "None")

    # Read logs/mission_metrics.json
    metrics_path = project_root / "logs" / "mission_metrics.json"
    if not metrics_path.exists():
        logger.error("mission_metrics.json not found after run!")
        return None

    try:
        with open(metrics_path, "r") as f:
            metrics_data = json.load(f)
        return metrics_data
    except Exception as e:
        logger.error("Failed to read metrics: %s", e)
        return None


def main():
    parser = argparse.ArgumentParser(description="UAV-X Batch Evaluation Matrix Runner")
    parser.add_argument("--worlds", type=str, default="open_field,urban_canyon,mountain_pass",
                        help="Comma-separated worlds to test")
    parser.add_argument("--scenarios", type=str, default="baseline,relay_failure,rf_jamming_zone",
                        help="Comma-separated scenarios to test")
    parser.add_argument("--quick", action="store_true", help="Run quick 10s smoke-scale missions")
    parser.add_argument("--full", action="store_true", help="Run full 180s evaluation missions")
    parser.add_argument("--sim-mode", choices=["sitl", "realtime"], default="sitl", help="Simulation mode (default: sitl)")
    parser.add_argument("--out-csv", type=str, default="logs/evaluation_matrix_summary.csv", help="Output CSV summary")
    parser.add_argument("--out-json", type=str, default="logs/evaluation_matrix_summary.json", help="Output JSON summary")
    args = parser.parse_args()

    worlds = [w.strip() for w in args.worlds.split(",") if w.strip()]
    scenarios = [s.strip() for s in args.scenarios.split(",") if s.strip()]
    duration_s = 10.0 if args.quick else (180.0 if args.full else 10.0)

    venv_python = Path("/home/azureuser/uavx-env/bin/python")
    python_bin = str(venv_python) if venv_python.exists() else sys.executable

    logger.info("==========================================================")
    logger.info("        UAV-X Automated Batch Evaluation Harness          ")
    logger.info("==========================================================")
    logger.info("Worlds:     %s", worlds)
    logger.info("Scenarios:  %s", scenarios)
    logger.info("Duration:   %.1f seconds per run", duration_s)
    logger.info("Sim Mode:   %s", args.sim_mode.upper())
    logger.info("Total Runs: %d", len(worlds) * len(scenarios))
    logger.info("==========================================================")

    results_table: List[Dict[str, Any]] = []

    for world in worlds:
        for scenario in scenarios:
            logger.info(">>> Running Benchmark: World='%s', Scenario='%s'", world, scenario)

            if args.sim_mode == "sitl":
                stop_sitl_processes()
                ok = start_sitl_simulation(world_name=world, num_uavs=3)
                if not ok:
                    logger.warning("SITL startup timed out for world %s, attempting run regardless...", world)

            metrics = run_mission_evaluation(
                world_name=world,
                scenario_name=scenario,
                duration_s=duration_s,
                sim_mode=args.sim_mode,
                is_quick=args.quick,
                python_bin=python_bin,
            )

            if args.sim_mode == "sitl":
                stop_sitl_processes()

            # Extract fields for scorecard
            row = {
                "World": world,
                "Scenario": scenario,
                "Completion_Rate_Pct": 0.0,
                "Score": 0.0,
                "PDR": 1.0,
                "Latency_ms": 0.0,
                "Downtime_s": 0.0,
                "Reallocations": 0,
                "MTTR_s": 0.0,
                "Collisions": 0,
            }

            if metrics:
                row["Completion_Rate_Pct"] = round(metrics.get("mission_completion_rate_pct", 0.0), 1)
                row["Score"] = round(metrics.get("priority_weighted_score", 0.0), 2)
                pdr = metrics.get("packet_delivery_ratio")
                row["PDR"] = "N/A" if pdr is None else round(pdr, 3)
                row["Latency_ms"] = round(metrics.get("average_latency_ms", 0.0), 1)
                row["Downtime_s"] = round(metrics.get("comms_downtime_s", 0.0), 2)
                row["Reallocations"] = int(metrics.get("relay_reallocations", 0))
                row["MTTR_s"] = round(metrics.get("average_recovery_time_s", 0.0), 2)
                row["Collisions"] = int(metrics.get("collision_risks", 0))

            results_table.append(row)
            logger.info("Result: %s", row)

    # Save outputs
    csv_path = project_root / args.out_csv
    json_path = project_root / args.out_json
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    # Write CSV
    if results_table:
        fieldnames = list(results_table[0].keys())
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(results_table)
        logger.info("✓ Saved evaluation matrix CSV to %s", csv_path)

    # Write JSON
    with open(json_path, "w") as f:
        json.dump(results_table, f, indent=2)
    logger.info("✓ Saved evaluation matrix JSON to %s", json_path)

    # Print summary table in terminal
    logger.info("\n" + "=" * 105)
    logger.info("                             EVALUATION MATRIX SCORECARD                                  ")
    logger.info("=" * 105)
    header = f"{'World':<15} | {'Scenario':<16} | {'Comp %':<8} | {'Score':<8} | {'PDR':<6} | {'Lat(ms)':<8} | {'Down(s)':<8} | {'Realloc':<8} | {'Collisions'}"
    logger.info(header)
    logger.info("-" * 105)
    for r in results_table:
        logger.info(
            f"{r['World']:<15} | {r['Scenario']:<16} | {r['Completion_Rate_Pct']:<8.1f} | {r['Score']:<8.2f} | {r['PDR']:<6.3f} | {r['Latency_ms']:<8.1f} | {r['Downtime_s']:<8.2f} | {r['Reallocations']:<8d} | {r['Collisions']}"
        )
    logger.info("=" * 105)


if __name__ == "__main__":
    main()
