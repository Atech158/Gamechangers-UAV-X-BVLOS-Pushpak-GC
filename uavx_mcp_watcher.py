#!/usr/bin/env python3
"""
UAVX MCP Watcher Server.
Exposes Model Context Protocol (MCP) tools for monitoring workspace state,
architecture summaries, core orchestrator code, and active git deltas.
"""

from __future__ import annotations
import os
import subprocess
from pathlib import Path
from fastmcp import FastMCP

# Define workspace directory
WORKSPACE_DIR = Path("/home/azureuser/uavx_project")
if not WORKSPACE_DIR.exists():
    WORKSPACE_DIR = Path("/home/azureuser/uavx-project")

# Initialize FastMCP Server
mcp = FastMCP("uavx_mcp_watcher")

CORE_ORCHESTRATOR_FILES = [
    "src/uavx/swarm_orchestrator.py",
    "src/uavx/config.py",
    "scripts/run_swarm_mission.py",
    "src/uavx/planner/mission_planner.py",
    "src/uavx/relay/relay_manager.py",
    "src/uavx/reconfig/reconfig_handler.py",
    "src/uavx/safety/safety_monitor.py",
    "src/uavx/fault/fault_injector.py",
    "src/uavx/bridge/physical_network_bridge.py",
    "src/uavx/network/ns3_client.py",
    "src/uavx/flight/mavsdk_interface.py",
]


@mcp.tool()
def get_workspace_summary() -> str:
    """
    Run tree on the uavx_project directory (ignoring __pycache__ and venv) and
    read the contents of core orchestrator files.
    Returns a comprehensive overview of project architecture and baseline code.
    """
    # 1. Run tree command
    tree_output = ""
    try:
        res = subprocess.run(
            ["tree", "-I", "__pycache__|venv|uavx-env|.git|*.pyc|*.mp4|*.zip|*.mcap", str(WORKSPACE_DIR)],
            capture_output=True,
            text=True,
            cwd=str(WORKSPACE_DIR),
            timeout=15,
        )
        if res.returncode == 0:
            tree_output = res.stdout
        else:
            tree_output = f"tree command exited with code {res.returncode}:\n{res.stderr}"
    except Exception as e:
        tree_output = f"Error running tree: {e}"

    # 2. Read core orchestrator files
    core_files_content = []
    for rel_path in CORE_ORCHESTRATOR_FILES:
        file_path = WORKSPACE_DIR / rel_path
        if file_path.is_file():
            try:
                content = file_path.read_text(encoding="utf-8")
                core_files_content.append(
                    f"### File: `{rel_path}`\n```python\n{content}\n```"
                )
            except Exception as e:
                core_files_content.append(
                    f"### File: `{rel_path}`\nError reading file: {e}"
                )

    files_section = "\n\n".join(core_files_content)

    architecture_overview = """# UAVX Autonomous Swarm Coordination & DTN Architecture

## Overview
UAVX is a distributed multi-UAV mission execution, coordination, and simulation framework featuring:
1. **Dynamic Tasking & Navigation**: Coordinates multi-drone survey missions with GPS-to-local coordinate transforms and PoI prioritization.
2. **Delay-Tolerant Networking (DTN) & Opportunistic Mesh**: Hop-by-hop packet routing, store-and-forward buffers, and end-to-end ACKs across aerial relays.
3. **Continuous Heartbeat & Autonomous Reconfiguration**: 3-ping failure detection, dynamic role reallocation (Surveyor <-> Relay), and self-healing topologies.
4. **Data Mule & Recovery Protocols**: Altitude climb, mid-flight recovery, and physical delivery upon total communication loss.
5. **Safety & Geofencing**: Strict 3D operational bounds, speed constraints, battery critical RTH thresholds, and collision avoidance envelopes.
6. **Physical / NS-3 Network Bridge**: Real-time RF link emulation, LOS calculations with SDF obstacle loading, and dynamic packet loss injection.
"""

    summary_str = f"""{architecture_overview}

## Workspace Directory Tree
```text
{tree_output}
```

## Core Orchestrator Files & Baseline Code
{files_section}

Initial ingest complete. Use get_workspace_delta for future checks."""

    return summary_str


@mcp.tool()
def get_workspace_delta() -> str:
    """
    Run git diff HEAD on the uavx_project directory to capture recent edits made in the IDE.
    If there is no diff, returns 'No changes detected'. If there is a diff, returns the exact delta.
    """
    try:
        res = subprocess.run(
            ["git", "diff", "HEAD"],
            capture_output=True,
            text=True,
            cwd=str(WORKSPACE_DIR),
            timeout=15,
        )
        if res.returncode != 0:
            return f"git diff HEAD failed with code {res.returncode}: {res.stderr}"

        diff_output = res.stdout
        if not diff_output.strip():
            return "No changes detected"
        return diff_output
    except Exception as e:
        return f"Error running git diff HEAD: {e}"


if __name__ == "__main__":
    mcp.run(transport="stdio")
