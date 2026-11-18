#!/usr/bin/env python3
"""
Main application server for UAVX ChatGPT Plugin per OpenAI specification:
https://developers.openai.com/plugins/build/plugins
"""

from __future__ import annotations
import json
import os
import subprocess
from pathlib import Path
from typing import Dict, Any

from fastapi import FastAPI, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse, PlainTextResponse, HTMLResponse
import uvicorn

# Define workspace directory
WORKSPACE_DIR = Path("/home/azureuser/uavx_project")
if not WORKSPACE_DIR.exists():
    WORKSPACE_DIR = Path("/home/azureuser/uavx-project")

PLUGIN_DIR = Path(__file__).resolve().parent

app = FastAPI(
    title="UAVX Workspace Watcher",
    description="Plugin for ChatGPT to inspect UAVX workspace summary, architecture, baseline code, and live git deltas.",
    version="1.0.0",
)

# Enable CORS for ChatGPT web client
app.add_middleware(
    CORSMiddleware,
    allow_origins=[
        "https://chat.openai.com",
        "https://chatgpt.com",
        "http://localhost:8000",
        "*",
    ],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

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


def generate_workspace_summary() -> str:
    """Generate workspace directory tree, architecture overview, and core code."""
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


def generate_workspace_delta() -> str:
    """Capture live git diff HEAD."""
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


@app.get("/.well-known/ai-plugin.json", include_in_schema=False)
def get_plugin_manifest():
    manifest_path = PLUGIN_DIR / ".well-known" / "ai-plugin.json"
    if manifest_path.exists():
        return JSONResponse(content=json.loads(manifest_path.read_text(encoding="utf-8")))
    return JSONResponse(
        content={
            "schema_version": "v1",
            "name_for_human": "UAVX Watcher",
            "name_for_model": "uavx_workspace_watcher",
            "description_for_human": "Inspect UAVX project architecture, source code, and live git deltas.",
            "description_for_model": "Plugin for inspecting the UAVX workspace architecture, full orchestrator codebase, and live git diff deltas.",
            "auth": {"type": "none"},
            "api": {"type": "openapi", "url": "http://localhost:8000/openapi.yaml"},
            "logo_url": "http://localhost:8000/logo.png",
            "contact_email": "support@example.com",
            "legal_info_url": "http://localhost:8000/legal",
        }
    )


@app.get("/openapi.yaml", include_in_schema=False)
def get_openapi_spec_yaml():
    yaml_path = PLUGIN_DIR / "openapi.yaml"
    if yaml_path.exists():
        return Response(content=yaml_path.read_text(encoding="utf-8"), media_type="text/yaml")
    return Response(content="", media_type="text/yaml")


@app.get("/openapi.json", include_in_schema=False)
def get_openapi_spec_json():
    json_path = PLUGIN_DIR / "openapi.json"
    if json_path.exists():
        return JSONResponse(content=json.loads(json_path.read_text(encoding="utf-8")))
    return JSONResponse(content=app.openapi())


@app.get("/logo.png", include_in_schema=False)
def get_logo():
    logo_file = PLUGIN_DIR / "logo.png"
    if logo_file.exists():
        return Response(content=logo_file.read_bytes(), media_type="image/png")
    transparent_png = b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01\x08\x06\x00\x00\x00\x1f\x15c4\x00\x00\x00\rIDATx\x9cc`\x00\x00\x00\x02\x00\x01H\xaf\xa4q\x00\x00\x00\x00IEND\xaeB`\x82"
    return Response(content=transparent_png, media_type="image/png")


@app.get("/legal", include_in_schema=False)
def get_legal_info():
    return HTMLResponse(content="<html><body><h1>UAVX Workspace Watcher Legal & Privacy Information</h1><p>Open-source project inspection tool. No external data telemetry retained.</p></body></html>")


@app.get("/get_workspace_summary", summary="Get Workspace Summary", operation_id="get_workspace_summary")
@app.get("/workspace/summary", include_in_schema=False)
def get_workspace_summary_endpoint():
    """
    Runs tree on the uavx_project directory (ignoring __pycache__ and venv) and
    reads the contents of core orchestrator files.
    Returns a comprehensive overview of project architecture and baseline code.
    """
    summary_text = generate_workspace_summary()
    return JSONResponse(content={"summary": summary_text})


@app.get("/get_workspace_delta", summary="Get Workspace Delta", operation_id="get_workspace_delta")
@app.get("/workspace/delta", include_in_schema=False)
def get_workspace_delta_endpoint():
    """
    Runs git diff HEAD on the uavx_project directory to capture recent edits made in the IDE.
    If there is no diff, returns 'No changes detected'. If there is a diff, returns the exact delta.
    """
    delta_text = generate_workspace_delta()
    return JSONResponse(content={"delta": delta_text})


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Run UAVX ChatGPT Plugin Server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000)")
    args = parser.parse_args()

    print(f"Starting UAVX ChatGPT Plugin Server on http://{args.host}:{args.port}")
    uvicorn.run(app, host=args.host, port=args.port)
