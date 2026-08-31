#!/usr/bin/env python3
"""
UAV-X Swarm Mission Runner.
Main entry point for executing autonomous multi-UAV disaster survey & resilient mesh network missions.
"""

import argparse
import asyncio
import logging
import signal
import sys
from pathlib import Path

# Add src to python path
project_root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(project_root / "src"))

from uavx.config import load_mission_config
from uavx.swarm_orchestrator import SwarmOrchestrator


logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] (%(name)s) %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("SwarmMission")


def main():
    parser = argparse.ArgumentParser(description="UAV-X Autonomous Swarm Mission Runner")
    parser.add_argument("--config", default="config/default_mission.yaml", help="Path to mission YAML config")
    parser.add_argument("--sim-mode", choices=["sitl", "mock"], default="mock", help="Simulation mode: sitl or mock (default: mock)")
    parser.add_argument("--duration", type=float, default=60.0, help="Maximum mission duration in seconds (default: 60s)")
    parser.add_argument("--altitude", type=float, default=15.0, help="Target cruise altitude in meters (default: 15m)")
    args = parser.parse_args()

    logger.info("==========================================================")
    logger.info("          UAV-X Swarm Mission Runner (Phase 1)            ")
    logger.info("==========================================================")
    logger.info("Config file: %s", args.config)
    logger.info("Simulation Mode: %s", args.sim_mode.upper())
    logger.info("Max Duration: %.1f s | Cruise Altitude: %.1f m", args.duration, args.altitude)

    try:
        config = load_mission_config(args.config)
    except Exception as e:
        logger.error("Failed to load mission config: %s", e)
        sys.exit(1)

    orchestrator = SwarmOrchestrator(config=config, sim_mode=args.sim_mode)

    # Attach signal handlers for graceful shutdown on Ctrl+C / SIGINT
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)

    def handle_sigint():
        logger.warning("\n[Signal] Interrupt received! Triggering graceful swarm teardown...")
        orchestrator._shutdown_event.set()

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, handle_sigint)
        except NotImplementedError:
            pass  # For Windows or non-main threads

    try:
        summary = loop.run_until_complete(orchestrator.run(max_duration_s=args.duration))
        logger.info("\n==========================================================")
        logger.info("               STAGE 1 EVALUATION RESULTS                 ")
        logger.info("==========================================================")
        logger.info("Mission Completion Rate:      %.1f%% (%d/%d PoIs)", summary.mission_completion_rate_pct, summary.completed_pois, summary.total_pois)
        logger.info("Priority-Weighted Score:      %.2f / 100.0", summary.priority_weighted_score)
        logger.info("Packet Delivery Ratio (PDR):  %.3f (%d/%d packets)", summary.packet_delivery_ratio, summary.total_packets_delivered, summary.total_packets_generated)
        logger.info("Average Hop-by-Hop Latency:   %.2f ms", summary.average_latency_ms)
        logger.info("Comms Downtime:               %.2f s", summary.comms_downtime_s)
        logger.info("Relay Role Reallocations:     %d", summary.relay_reallocations)
        logger.info("Fault Recovery Events:        %d (Avg recovery: %.2fs)", summary.resolved_failure_events, summary.average_recovery_time_s)
        logger.info("Safety Violations:            %d (Geofence: %d, Collisions: %d)", summary.total_safety_violations, summary.geofence_violations, summary.collision_risks)
        logger.info("Summary JSON Log:             %s", orchestrator.metrics_logger.summary_file)
        logger.info("==========================================================")
    except KeyboardInterrupt:
        logger.warning("KeyboardInterrupt caught, running shutdown...")
        loop.run_until_complete(orchestrator.shutdown())
    finally:
        loop.close()


if __name__ == "__main__":
    main()
