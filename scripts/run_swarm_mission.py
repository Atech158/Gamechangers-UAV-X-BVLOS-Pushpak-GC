#!/usr/bin/env python3
"""
UAV-X Swarm Mission Runner (Stage 2: DTN Mesh & Fault Tolerance).
Main entry point for executing autonomous multi-UAV disaster survey & resilient mesh network missions.
"""

import argparse
import asyncio
import logging
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

# Add src to python path
project_root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(project_root / "src"))

from uavx.config import load_mission_config, MISSION_MAX_DURATION_S
from uavx.swarm_orchestrator import FleetRoutePlanningError, SwarmOrchestrator
from uavx.telemetry.pdr import format_pdr
from uavx.flight.recovery_outcome import needs_attention


logs_dir = project_root / "logs"
logs_dir.mkdir(parents=True, exist_ok=True)
orchestrator_log_file = logs_dir / "orchestrator_execution.log"

file_handler = logging.FileHandler(orchestrator_log_file, mode="a", encoding="utf-8")
console_handler = logging.StreamHandler(sys.stdout)
formatter = logging.Formatter("%(asctime)s [%(levelname)s] (%(name)s) %(message)s", datefmt="%H:%M:%S")
file_handler.setFormatter(formatter)
console_handler.setFormatter(formatter)

root_logger = logging.getLogger()
root_logger.setLevel(logging.INFO)
root_logger.addHandler(file_handler)
root_logger.addHandler(console_handler)

logger = logging.getLogger("SwarmMission")


def refuse_unseparated_fleet(orchestrator):
    """
    User decision 2026-11-24: the 20 m rule holds whenever two UAVs are airborne, takeoff and landing included. A fleet
    of two or more real vehicles is therefore flown only with separation enforcement on (config/first_flight_2uav.yaml).
    """
    cfg = getattr(orchestrator, "fleet_safety_cfg", None)
    if (getattr(orchestrator, "sim_mode", None) == "sitl" and cfg is not None
            and len(getattr(orchestrator, "fleet_identities", ())) > 1 and not cfg.enforce_min_separation):
        logger.critical("Refused: %d vehicles without fleet_safety.enforce_min_separation. Nothing was started.",
                        len(orchestrator.fleet_identities))
        sys.exit(2)


def staged_failure_exit_code(reason):
    """Exit 4 signals a staged flight failure requiring safety review."""
    return 4 if reason in {
        'STAGED_DEGRADED', 'STAGED_COMMAND_FAILED', 'STAGED_TIMEOUT',
        'STAGED_ABORT_HOLD', 'STAGED_SEPARATION_UNVERIFIED',
    } else 0


def main():
    parser = argparse.ArgumentParser(description="UAV-X Autonomous Swarm Mission Runner (Stage 2 DTN)")
    parser.add_argument("--config", default="config/default_mission.yaml", help="Path to mission YAML config")
    parser.add_argument("--sim-mode", choices=["sitl", "realtime"], default="realtime", help="Simulation mode: sitl or realtime (default: realtime)")
    parser.add_argument("--realtime", action="store_true", default=True, help="Enforce 100% real-time wall-clock pacing (1:1 real-time factor)")
    parser.add_argument("--duration", type=float, default=MISSION_MAX_DURATION_S, help="Maximum simulation mission duration in seconds (default: 2700.0s / 45 mins)")
    parser.add_argument("--wall-clock-timeout", type=float, default=None,
                        help="Wall-clock watchdog in seconds; 0 disables it. Default: 20 minutes in wall-time modes. On simulation time "
                             "it is budgeted from --duration at the slowest supported real-time factor (see timebase.py)")
    parser.add_argument("--evaluation-params", type=str, default=None,
                        help="Official parameters file (test/params.yaml: R_SAFE, R_COMM, T_MAX_BATTERY). Overrides the mission config")
    parser.add_argument("--altitude", type=float, default=15.0, help="Target cruise altitude in meters (default: 15m)")
    parser.add_argument("--num-uavs", type=int, default=None, help="Number of active UAVs to use from fleet config (e.g. 3, 5, 8)")
    parser.add_argument("--smoke-test", action="store_true", help="Isolate logs under logs/smoke_tests/")
    parser.add_argument("--log-dir", type=str, default=None, help="Custom output directory for flight telemetry and summary")
    parser.add_argument("--world", type=str, default=None,
                        help="World name (e.g. urban_canyon, mountain_pass). Loads worlds/<name>.sdf for LoS obstacles.")
    parser.add_argument(
        "--fault-scenario",
        choices=[
            "none",
            "relay_failure",
            "surveyor_failure",
            "total_signal_loss",
            "data_mule_recovery",
            "data_mule_no_recovery",
            "surveyor_low_battery",
            "rf_jamming_zone",
        ],
        default="none",
        help="Simulated fault scenario to inject during mission",
    )
    parser.add_argument("--disturbances", type=str, default=None,
                        help="Disturbance command string (e.g. '/UAV-fail-3 --mode sudden --at 15s; /COMMS-outage --link UAV_4-GCS_0 --duration 20s --at 10s')")
    parser.add_argument("--disturbance-file", type=str, default=None,
                        help="Path to disturbance scenario file (JSON, YAML, or command list text file)")
    parser.add_argument("--interactive", action="store_true", default=False,
                        help="Enable interactive terminal command prompt for dynamic disturbance injection")
    parser.add_argument("--flight-backend", choices=["mavsdk", "ardupilot"], default=None,
                        help="Flight backend (default: config flight_backend.backend, else mavsdk). "
                             "'ardupilot' binds ONE UAVSim vehicle from the manifest; requires --sim-mode sitl to fly.")
    parser.add_argument("--uavsim-manifest", type=str, default=None,
                        help="UAVSim manifest path (default: config flight_backend.uavsim_manifest_path)")
    parser.add_argument("--uavsim-vehicle", type=str, default=None,
                        help="Manifest vehicle name or sysid (default: lowest manifest index)")
    parser.add_argument("--deadline-epoch", type=float, default=None,
                        help="Phase 2F-1c0 (multi-UAV short hop): absolute UNIX time at which mission progression stops "
                             "and staggered recovery begins (runbook: T0 + 720). Default: process start + "
                             "short_hop.deadline_wall_s. Recovery is never cut short by it.")
    parser.add_argument("--uavsim-vehicles", type=str, default=None,
                        help="Phase 2F multi-UAV: a count (e.g. 2) or comma list of manifest names/sysids, at most 10. "
                             "Overrides --uavsim-vehicle. Default: single-UAV mode")
    parser.add_argument("--flight-pins", type=str, default=None,
                        help="Authorized commit, file, binary and overlay hashes (uavx/safety/flight_pins.py). Required when "
                             "fleet_safety.require_flight_pins is on; also turns on the ground-truth guard")
    parser.add_argument("--m001-weights", type=str, default=None,
                        help="DEMO1: path to the M001 five-class detector's best.pt. Refused (clear error, no "
                             "fallback) unless its sha256 matches the required value. Off by default; also settable "
                             "via PUSHPAK_M001_WEIGHTS. Evidence under <log-dir>/demo1/")
    parser.add_argument("--m001-python", type=str, default=None,
                        help="Interpreter with ultralytics+torch for the M001 sidecar (default: PUSHPAK_M001_PYTHON "
                             "env, else this interpreter)")
    parser.add_argument("--demo-console-port", type=int, default=None,
                        help="DEMO1: start the minimal disturbance console on 127.0.0.1 at this port (e.g. 8765). "
                             "Off by default. Token written to <log-dir>/demo1/console_token")
    parser.add_argument("--voice", action="store_true", default=False, help="Enable real-time GCS voice annunciator via web bridge")
    parser.add_argument("--record-video", action="store_true", default=False, help="Record 1080p headless Gazebo video via Xvfb and Camera Director")
    parser.add_argument("--video-output", type=str, default=None, help="Custom output MP4 path (default: docs/videos/...)")
    args = parser.parse_args()

    # Resolve world SDF path
    world_name = args.world or os.environ.get("WORLD_NAME", "")
    world_sdf_path = ""
    if world_name and world_name != "default":
        candidate = project_root / "worlds" / f"{world_name}.sdf"
        if candidate.exists():
            world_sdf_path = str(candidate)
            logger.info("World SDF: %s", world_sdf_path)
        else:
            logger.warning("World SDF not found: %s (LoS obstacles disabled)", candidate)

    # Determine video recording settings
    video_proc = None
    director_proc = None
    target_video_file = None
    if args.record_video:
        videos_dir = project_root / "docs" / "videos"
        videos_dir.mkdir(parents=True, exist_ok=True)
        if args.video_output:
            target_video_file = Path(args.video_output)
        elif args.smoke_test:
            target_video_file = videos_dir / "smoke_test_gazebo.mp4"
        else:
            target_video_file = videos_dir / "pushpak_swarm_gazebo_full.mp4"

        # Ensure Xvfb virtual framebuffer on DISPLAY=:99
        disp = os.environ.get("DISPLAY", ":99")
        try:
            xvfb_check = subprocess.run(["pgrep", "-f", "Xvfb :99"], capture_output=True, text=True)
            if not xvfb_check.stdout.strip():
                logger.info("Starting virtual framebuffer Xvfb on display :99 (1920x1080x24)...")
                subprocess.Popen(["Xvfb", ":99", "-screen", "0", "1920x1080x24", "-ac"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                time.sleep(1.0)
            os.environ["DISPLAY"] = ":99"
        except Exception as e:
            logger.warning("Failed to initialize Xvfb: %s", e)

        # Start ffmpeg X11 capture
        try:
            logger.info("Starting ffmpeg 1080p 30 FPS video recorder -> %s", target_video_file)
            ffmpeg_cmd = [
                "ffmpeg", "-y",
                "-f", "x11grab",
                "-video_size", "1920x1080",
                "-framerate", "30",
                "-draw_mouse", "0",
                "-i", ":99.0",
                "-c:v", "libx264",
                "-preset", "fast",
                "-pix_fmt", "yuv420p",
                str(target_video_file),
            ]
            video_proc = subprocess.Popen(ffmpeg_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            logger.error("Failed to launch ffmpeg video recorder: %s", e)

    logger.info("==========================================================")
    logger.info("   UAV-X Swarm Mission Runner (Stage 2: DTN Architecture)  ")
    logger.info("==========================================================")
    logger.info("Config file: %s", args.config)
    logger.info("Simulation Mode: %s", args.sim_mode.upper())
    logger.info("Max Duration: %.1f s | Cruise Altitude: %.1f m | Fleet Size: %s", args.duration, args.altitude, args.num_uavs or "ALL")
    logger.info("Voice Annunciator: %s", "ENABLED (Port 8080)" if args.voice else "DISABLED")
    logger.info("Video Recording: %s", f"ENABLED ({target_video_file})" if args.record_video else "DISABLED")
    if world_name:
        logger.info("World: %s", world_name)
    if args.fault_scenario != "none":
        logger.info("Fault Scenario: %s", args.fault_scenario)
    if args.smoke_test:
        logger.info("Mode: SMOKE TEST (Logs routed to logs/smoke_tests/)")

    try:
        config = load_mission_config(args.config)
    except Exception as e:
        logger.critical("Failed to load mission config: %s. Nothing was started.", e)
        sys.exit(2)
    from uavx.competition import (apply_evaluation_params, clarification_findings,
                                  evaluation_params_path, load_evaluation_params)
    params_path = evaluation_params_path(args.evaluation_params or config.evaluation_params_path)
    try:
        params = load_evaluation_params(params_path)
        logger.info("Evaluation parameters from %s: %s", params_path, params)
        for finding in apply_evaluation_params(params, config) + clarification_findings(params):
            logger.warning("Evaluation parameters: %s", finding)
    except (OSError, ValueError) as e:
        logger.critical("Failed to load evaluation parameters from %s: %s. Nothing was started.", params_path, e)
        sys.exit(2)
    # Load disturbances from CLI arguments or disturbance file
    disturbances_input = None
    if args.disturbance_file:
        d_file = Path(args.disturbance_file)
        if d_file.exists():
            with open(d_file, "r", encoding="utf-8") as df:
                content = df.read()
            if d_file.suffix in (".yaml", ".yml"):
                import yaml
                disturbances_input = yaml.safe_load(content)
            elif d_file.suffix == ".json":
                import json
                disturbances_input = json.loads(content)
            else:
                disturbances_input = content
            logger.info("Loaded disturbance scenario from: %s", d_file)
        else:
            logger.error("Disturbance file not found: %s", d_file)
            sys.exit(1)
    elif args.disturbances:
        disturbances_input = args.disturbances
        logger.info("Loaded disturbances from CLI string: %s", disturbances_input)

    try:
        orchestrator = SwarmOrchestrator(
            config=config,
            sim_mode=args.sim_mode,
            num_uavs=args.num_uavs,
            is_smoke_test=args.smoke_test,
            custom_log_dir=args.log_dir,
            world_sdf_path=world_sdf_path,
            fault_scenario=args.fault_scenario,
            enable_voice=args.voice,
            disturbances=disturbances_input,
            flight_backend=args.flight_backend,
            uavsim_manifest=args.uavsim_manifest,
            uavsim_vehicle=args.uavsim_vehicle,
            deadline_epoch_s=args.deadline_epoch,
            uavsim_vehicles=args.uavsim_vehicles,
            flight_pins=args.flight_pins,
            m001_weights=args.m001_weights,
            m001_python=args.m001_python,
        )
    except FleetRoutePlanningError as exc:
        logger.error("Exit 2: fleet route planning refused the mission before takeoff: %s", exc)
        sys.exit(2)
    if args.sim_mode == "sitl" and getattr(getattr(orchestrator, "fleet_safety_cfg", None), "require_flight_pins", False):
        from uavx.safety.flight_pins import ground_truth_guard
        sys.addaudithook(ground_truth_guard)

    refuse_unseparated_fleet(orchestrator)

    # Start Gazebo Camera Director if video recording is enabled
    if args.record_video:
        try:
            director_cmd = [
                sys.executable,
                str(project_root / "tools" / "gazebo_camera_director.py"),
                "--duration", str(args.duration),
                "--log-dir", str(orchestrator.flight_logger.run_dir),
            ]
            director_proc = subprocess.Popen(director_cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            logger.info("Launched Gazebo Camera Director (PID: %d)", director_proc.pid)
        except Exception as e:
            logger.warning("Failed to launch Gazebo Camera Director: %s", e)

    # Start Mobile Voice Alert Broadcaster only if --voice is requested
    if args.voice:
        from uavx.telemetry.mobile_audio_server import start_mobile_audio_server, stop_mobile_audio_server
        mobile_url = start_mobile_audio_server(port=8080)
        if mobile_url:
            logger.info("==========================================================")
            logger.info("  📱 GCS VOICE ALERTS: Open in browser/phone →")
            logger.info("     %s", mobile_url)
            logger.info("==========================================================")

    async def execute_mission():
        console_server, console_task = None, None
        if args.demo_console_port:
            from uavx.disturbance.console_app import start_console
            # Started (and confirmed listening) before the mission task below, so the operator can
            # open it as soon as the sim starts; it is only stopped after the mission (including
            # RTL/landing/recovery) is fully done, in the finally block below.
            _, console_server, console_task = await start_console(
                orchestrator, orchestrator.flight_logger.run_dir, port=args.demo_console_port)
            logger.info("DEMO1 disturbance console: http://127.0.0.1:%d/ (token in <log-dir>/demo1/console_token)",
                       args.demo_console_port)
        mission = asyncio.create_task(orchestrator.run(max_duration_s=args.duration, wall_clock_timeout_s=args.wall_clock_timeout))
        reader = None

        # If interactive console is requested, launch non-blocking stdin reader loop
        if args.interactive:
            async def interactive_reader():
                loop = asyncio.get_running_loop()
                print("\n[GCS Interactive Disturbance Console Ready] Type commands e.g. '/UAV-fail-3 --mode sudden' or '/COMMS-outage --link UAV_3-GCS_0 --duration 10s'\n")
                while orchestrator._running:
                    try:
                        line = await loop.run_in_executor(None, sys.stdin.readline)
                        if not line:
                            break
                        line = line.strip()
                        if line:
                            rec = orchestrator.inject_disturbance(line)
                            print(f"[GCS Response] Event {rec.event_id}: {rec.status} ({rec.lifecycle_state})")
                    except Exception as e:
                        logger.error("Interactive console input error: %s", e)
                        break

            reader = asyncio.create_task(interactive_reader())

        # Phase 1.1: only the mission decides when the run ends. Before, the console reader finishing first (stdin EOF)
        # cancelled a flying mission, and any mission exception was dropped, so a crash exited 0.
        try:
            res = await mission
        finally:
            if reader is not None:
                reader.cancel()
            if console_task is not None:
                from uavx.disturbance.console_app import stop_console
                await stop_console(console_server, console_task)
        if res is not None:
            return res
        logger.critical("The mission returned no summary; recovery status %s.",
                        getattr(orchestrator, "safety_timeline", {}).get("recovery_status") or "UNKNOWN")
        return orchestrator.metrics_logger.generate_summary(
            orchestrator.planner,
            orchestrator.relay_manager,
            orchestrator.reconfig,
            orchestrator.safety,
            wall_clock_duration_s=time.perf_counter() - orchestrator._start_perf if hasattr(orchestrator, "_start_perf") and orchestrator._start_perf else 0.0,
            termination_reason=orchestrator._termination_reason,
        )

    try:
        summary = asyncio.run(execute_mission())
        logger.info("\n==========================================================")
        logger.info("               STAGE 2 EVALUATION RESULTS                 ")
        comp_rate = getattr(summary, "mission_completion_rate_pct", getattr(summary, "completion_rate_percent", 0.0))
        if comp_rate == 0.0 and summary.completed_pois > 0 and summary.total_pois > 0:
            comp_rate = (float(summary.completed_pois) / float(summary.total_pois)) * 100.0
        logger.info("Mission Completion Rate:      %s (%d/%d POIs)",
                    f"{comp_rate:.1f}%" if comp_rate is not None else "N/A", summary.completed_pois, summary.total_pois)
        logger.info("Termination Reason:           %s", getattr(summary, "termination_reason", "unknown"))
        logger.info("Wall-Clock Elapsed Time:      %.2f s", getattr(summary, "wall_clock_duration_s", 0.0))
        logger.info("Mission Duration:             %.2f s (%s)", getattr(summary, "mission_elapsed_time_s", 0.0),
                    getattr(summary, "mission_clock_source", "wall_clock"))
        logger.info("Real-Time Factor:             mean %s, min %s, max %s; stalls %s", getattr(summary, "rtf_mean", None),
                    getattr(summary, "rtf_min", None), getattr(summary, "rtf_max", None), getattr(summary, "sim_stall_events", 0))
        logger.info("Wall Watchdog:                %s (%s); simulator pauses %s", getattr(summary, "wall_watchdog_budget_s", None),
                    getattr(summary, "wall_watchdog_source", None), getattr(summary, "sim_pause_episodes", 0))
        reporting = getattr(summary, "detection_to_gcs", None)
        logger.info("Detection-to-GCS Latency:     %s", "NOT MEASURED (camera pipeline off)" if not reporting else
                    f"{reporting['detection_to_gcs']['reports_created']} reports, max {reporting['detection_to_gcs']['latency_max_s']} s, "
                    f"{reporting['detection_to_gcs']['status_counts']} (hop model; bandwidth assumed)")
        logger.info("Priority-Weighted Score:      %s",
                    f"{summary.priority_weighted_score:.2f} / 100.0" if summary.priority_weighted_score is not None else "N/A")
        logger.info("Packet Delivery Ratio (PDR):  %s", format_pdr(summary.total_packets_delivered, summary.total_packets_generated))
        logger.info("Average Hop Latency:          %.2f ms", summary.average_latency_ms)
        logger.info("DTN End-to-End ACKs Cleared:  %d packets", orchestrator.origin_cache_cleared_count)
        logger.info("Heartbeat Failures Detected:  %d events", orchestrator.node_failure_events_count)
        logger.info("Relay Role Reallocations:     %d", summary.relay_reallocations)
        logger.info("Data Mule Climbs / Recovs:    %d / %d", orchestrator.data_mule_climbs_count, orchestrator.data_mule_recoveries_count)
        logger.info("Data Mule Physical Deliveries:%d", orchestrator.data_mule_physical_deliveries_count)
        logger.info("Comms Downtime:               %.2f s", summary.comms_downtime_s)
        logger.info("Safety Compliance:            %s", getattr(summary, "safety_compliance", "UNVERIFIED"))
        logger.info("Safety Violations:            %d (Geofence: %d, Collisions: %d, Speed samples: %d, Speed episodes: %d)",
                    summary.total_safety_violations, summary.geofence_violations, summary.collision_risks,
                    summary.speed_violation_count, getattr(summary, "speed_violation_episodes", 0))
        logger.info("Horizontal Speed:             max %.2f m/s, limit %.2f + tolerance %.2f m/s, commanded %s m/s, governor %s",
                    summary.max_speed_recorded_mps, summary.max_flight_speed_limit_mps,
                    getattr(summary, "speed_noise_tolerance_mps", 0.0), getattr(summary, "speed_commanded_mps", None),
                    getattr(summary, "speed_governor_status", "NOT_APPLICABLE"))
        logger.info("Vertical Speed:               max %.2f m/s (3D max %.2f m/s)",
                    getattr(summary, "max_vertical_speed_recorded_mps", 0.0), getattr(summary, "max_3d_speed_recorded_mps", 0.0))
        logger.info("Return-to-Spawn Outcome:      %s; failsafe events: %s", getattr(summary, "rts_outcome", None),
                    getattr(summary, "failsafe_events", []))
        logger.info("Summary JSON Log:             %s", orchestrator.metrics_logger.summary_file)
        logger.info("==========================================================")

        # Stop Camera Director and Video Recorder cleanly
        if director_proc:
            director_proc.terminate()
        if video_proc:
            logger.info("Finalizing video capture...")
            video_proc.send_signal(signal.SIGINT)
            try:
                video_proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                video_proc.kill()

        if target_video_file and target_video_file.exists():
            logger.info("✓ Video Recording Saved: %s (Size: %.2f MB)", target_video_file, target_video_file.stat().st_size / (1024 * 1024))

        if args.voice:
            from uavx.telemetry.mobile_audio_server import stop_mobile_audio_server
            stop_mobile_audio_server()
        if getattr(summary, "termination_reason", None) == "FLEET_PREFLIGHT_FAILED":
            logger.error("Exit 2: fleet preflight refused the mission before takeoff.")
            sys.exit(2)
        if getattr(summary, "termination_reason", None) == "RECOVERY_UNCONFIRMED":
            logger.critical("Exit 3: recovery NOT confirmed (a vehicle may be airborne). Do NOT stop the simulator.")
            sys.exit(3)
        if getattr(summary, "termination_reason", None) == "MISSION_FAULT":
            logger.critical("Exit 5: the mission software failed. Recovery status: %s",
                            orchestrator.safety_timeline.get("recovery_status") or "UNKNOWN: do NOT stop the simulator")
            sys.exit(5)
        if getattr(summary, "termination_reason", None) in {
            "FLEET_PREFLIGHT_FAILED", "FLEET_NOT_VERIFIED", "FLIGHT_BACKEND_CONNECT_FAILED",
        }:
            logger.error("Exit 2: mission refused before takeoff (%s).", summary.termination_reason)
            sys.exit(2)
        if getattr(summary, "termination_reason", None) == "SHORT_HOP_RETURN_NOT_VERIFIED":
            logger.error("Landed and disarmed, but the RTL return was not verified: this flight is not accepted.")
            sys.exit(6)
        if getattr(summary, "termination_reason", None) == "SHORT_HOP_CAMERA_NOT_VERIFIED":
            logger.error("Landed and disarmed, but the vehicle's own camera stream was not verified: this flight is not "
                         "accepted (short_hop_result.camera).")
            sys.exit(7)
        if getattr(summary, "termination_reason", None) == "SHORT_HOP_RTF_NOT_VERIFIED":
            logger.error("Landed and disarmed, but the simulation ran below the accepted real-time factor for too long: "
                         "this flight is not accepted (short_hop_result.rtf).")
            sys.exit(8)
        if staged_failure_exit_code(getattr(summary, "termination_reason", None)):
            logger.error("Exit 4: staged flight failed (%s).", summary.termination_reason)
            sys.exit(4)
        if (getattr(summary, "termination_reason", None) == "RECOVERY_OPERATOR_INTERVENTION"
                or needs_attention(getattr(summary, "termination_reason", None), orchestrator.safety_timeline)):
            # Phase 2F-1c-C: every vehicle is down and disarmed, but a recovery decision needed a human: not a success.
            logger.critical("Exit 4: safety or recovery evidence requires operator attention (safety_timeline).")
            sys.exit(4)
    except Exception:
        # Phase 1.1: never reported as success. A vehicle may be airborne: the operator follows the crash procedure.
        logger.critical("Exit 5: the mission software failed outside its own recovery. Recovery status: %s. A vehicle may "
                        "be airborne: do NOT stop the simulator.",
                        getattr(orchestrator, "safety_timeline", {}).get("recovery_status") or "UNKNOWN", exc_info=True)
        for proc in (director_proc, video_proc):
            if proc:
                proc.terminate()
        sys.exit(5)
    except KeyboardInterrupt:
        logger.warning("\n[Signal] KeyboardInterrupt received! Triggering graceful swarm teardown...")
        if getattr(orchestrator, "altitude_plan", None) is not None and getattr(orchestrator, "_shutdown_started", False):
            # Phase 2F-1c0: multi-UAV signals are handled inside the mission loop; a recovery already ran or was
            # interrupted. Never start a second one from a fresh event loop.
            logger.critical("Recovery already started in the mission loop; no second recovery. Status: %s",
                            orchestrator.safety_timeline.get("recovery_status") or "UNKNOWN (BLOCKED)")
        else:
            asyncio.run(orchestrator.shutdown())
        if director_proc:
            director_proc.terminate()
        if video_proc:
            video_proc.send_signal(signal.SIGINT)
        if args.voice:
            from uavx.telemetry.mobile_audio_server import stop_mobile_audio_server
            stop_mobile_audio_server()


if __name__ == "__main__":
    main()
