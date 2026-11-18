---
name: uavx-workspace-watcher
description: Inspect UAVX swarm project architecture, directory tree, core orchestrator code, and live git diff deltas.
---

# UAVX Workspace Watcher Skill

This skill provides workspace awareness and live code monitoring for the UAVX Autonomous Swarm framework.

## Capabilities & Available Tools
1. `get_workspace_summary`: Runs `tree` on the workspace, reads core orchestrator files (`swarm_orchestrator.py`, `config.py`, `relay_manager.py`, `safety_monitor.py`, etc.), formats the project architecture, and returns baseline code.
2. `get_workspace_delta`: Runs `git diff HEAD` to capture live modifications made in the IDE.

## Usage Guidelines
- On initial session start or architectural inquiry: invoke `get_workspace_summary`.
- For subsequent checks or incremental code inspections: invoke `get_workspace_delta`.
