#!/usr/bin/env python3
"""
FastMCP Server for Shared Workspace Intelligence.
Exposes 10 standard MCP tools for ChatGPT, Claude, and Gemini over stdio.
"""

from __future__ import annotations
import json
import sys
from typing import Optional, List, Dict, Any
from fastmcp import FastMCP

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.context_manager import ContextManager

# Initialize FastMCP Server
mcp = FastMCP("uavx_workspace_intelligence")
context_mgr = ContextManager(DEFAULT_CONFIG)


@mcp.tool()
def get_project_context(client_id: str = "chatgpt", detail_level: str = "compact") -> str:
    """
    Provide ChatGPT/Claude with the current high-level project understanding.
    Returns project name, purpose, architecture, key modules, constraints, and phase status.
    detail_level can be 'compact' or 'detailed'.
    """
    res = context_mgr.get_project_context(client_id=client_id, detail_level=detail_level)
    return json.dumps(res, indent=2)


@mcp.tool()
def get_workspace_changes(
    client_id: str = "chatgpt",
    since_cursor: Optional[str] = None,
    limit: int = 20,
    include_details: bool = True,
    path_filter: Optional[str] = None,
    change_categories: Optional[List[str]] = None
) -> str:
    """
    Retrieve meaningful workspace changes that the requesting AI client has not yet acknowledged.
    """
    res = context_mgr.get_workspace_changes(
        client_id=client_id,
        since_cursor=since_cursor,
        limit=limit,
        include_details=include_details,
        path_filter=path_filter,
        change_categories=change_categories,
    )
    return json.dumps(res, indent=2)


@mcp.tool()
def get_file_context(
    file_path: str,
    start_line: Optional[int] = None,
    end_line: Optional[int] = None
) -> str:
    """
    Retrieve the relevant contents of a specific workspace file.
    Enforces path validation, security boundaries, bounded reads, and secret redaction.
    """
    res = context_mgr.get_file_context(file_path=file_path, start_line=start_line, end_line=end_line)
    return json.dumps(res, indent=2)


@mcp.tool()
def search_workspace(
    query: str,
    search_type: str = "code",
    max_results: int = 10
) -> str:
    """
    Search the indexed workspace for relevant code, configuration, documentation, tests, or symbols.
    search_type can be 'code' or 'symbol'.
    """
    res = context_mgr.search_workspace(query=query, search_type=search_type, max_results=max_results)
    return json.dumps(res, indent=2)


@mcp.tool()
def get_feature_status(feature_name: str) -> str:
    """
    Determine the verified implementation status of a named feature based on actual codebase inspection.
    """
    res = context_mgr.get_feature_status(feature_name=feature_name)
    return json.dumps(res, indent=2)


@mcp.tool()
def get_phase_status() -> str:
    """
    Retrieve the project roadmap, phase progress, and remaining acceptance criteria.
    """
    res = context_mgr.get_phase_status()
    return json.dumps(res, indent=2)


@mcp.tool()
def acknowledge_workspace_changes(
    client_id: str,
    change_ids: Optional[List[str]] = None,
    cursor: Optional[str] = None
) -> str:
    """
    Record that a specific set of changes has been delivered and processed by client_id.
    Advances only the specified client's delivery state idempotently.
    """
    res = context_mgr.acknowledge_workspace_changes(client_id=client_id, change_ids=change_ids, cursor=cursor)
    return json.dumps(res, indent=2)


@mcp.tool()
def record_phase_event(
    phase_name: str,
    event_type: str,
    evidence: str = "",
    notes: str = ""
) -> str:
    """
    Record explicit phase transitions and user-confirmed milestones (e.g. 'Phase 2 Complete').
    """
    res = context_mgr.record_phase_event(
        phase_name=phase_name,
        event_type=event_type,
        evidence=evidence,
        notes=notes,
    )
    return json.dumps(res, indent=2)


@mcp.tool()
def generate_context_pack(
    client_id: str = "chatgpt",
    focus_task: Optional[str] = None,
    output_format: str = "markdown"
) -> str:
    """
    Generate a complete, self-contained context pack for a new or existing AI conversation.
    """
    res = context_mgr.generate_context_pack(
        client_id=client_id,
        focus_task=focus_task,
        output_format=output_format,
    )
    if output_format == "markdown" and isinstance(res, dict) and "context_pack" in res:
        return res["context_pack"]
    return json.dumps(res, indent=2)


@mcp.tool()
def rescan_workspace(force_full: bool = False) -> str:
    """
    Request an explicit refresh of the workspace index and change detection.
    """
    res = context_mgr.rescan_workspace(force_full=force_full)
    return json.dumps(res, indent=2)


if __name__ == "__main__":
    mcp.run(transport="stdio")
