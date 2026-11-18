#!/usr/bin/env python3
"""
HTTP / REST & OpenAPI Bridge for ChatGPT and Remote AI Clients.
Exposes all 10 MCP tools via REST endpoints and OpenAPI specification.
"""

from __future__ import annotations
import json
from typing import Optional, List, Dict, Any
from pathlib import Path

from fastapi import FastAPI, Query, Body, HTTPException, Response
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse, PlainTextResponse, HTMLResponse
from pydantic import BaseModel, Field
import uvicorn

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.context_manager import ContextManager

app = FastAPI(
    title="UAV-X Shared Workspace Intelligence API",
    description="REST & OpenAPI Integration layer connecting ChatGPT and Claude to Antigravity Workspace.",
    version="1.0.0",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["https://chat.openai.com", "https://chatgpt.com", "*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

context_mgr = ContextManager(DEFAULT_CONFIG)


class AcknowledgeRequest(BaseModel):
    client_id: str = Field(..., description="Logical client identifier, e.g., 'chatgpt' or 'claude'")
    change_ids: Optional[List[str]] = Field(default=None, description="List of change IDs to acknowledge")
    cursor: Optional[str] = Field(default=None, description="Batch cursor to acknowledge")


class PhaseEventRequest(BaseModel):
    phase_name: str = Field(..., description="Name of phase, e.g., 'Phase 2'")
    event_type: str = Field(..., description="Type of event, e.g., 'MILESTONE_COMPLETE'")
    evidence: str = Field(default="", description="Verification evidence or test results")
    notes: str = Field(default="", description="Optional context or user notes")


@app.get("/.well-known/ai-plugin.json", include_in_schema=False)
def get_ai_plugin_manifest():
    manifest_path = DEFAULT_CONFIG.workspace_root / ".well-known" / "ai-plugin.json"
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
def get_openapi_yaml():
    yaml_path = DEFAULT_CONFIG.workspace_root / "openapi.yaml"
    if yaml_path.exists():
        return Response(content=yaml_path.read_text(encoding="utf-8"), media_type="text/yaml")
    return Response(content="", media_type="text/yaml")


@app.get("/openapi.json", include_in_schema=False)
def get_openapi_json():
    return JSONResponse(content=app.openapi())


# Tool 1
@app.get("/api/get_project_context", summary="Get Project Context")
def api_get_project_context(
    client_id: str = Query("chatgpt", description="Logical client ID"),
    detail_level: str = Query("compact", description="'compact' or 'detailed'")
):
    """Provide current high-level project architecture, purpose, and key modules."""
    return context_mgr.get_project_context(client_id=client_id, detail_level=detail_level)


# Tool 2
@app.get("/api/get_workspace_changes", summary="Get Workspace Changes")
def api_get_workspace_changes(
    client_id: str = Query("chatgpt", description="Logical client ID"),
    since_cursor: Optional[str] = Query(None, description="Cursor / batch ID"),
    limit: int = Query(20, description="Max changes to return"),
    include_details: bool = Query(True, description="Include diff snippet"),
    path_filter: Optional[str] = Query(None, description="Filter changes by path"),
):
    """Retrieve meaningful workspace changes that the client has not yet acknowledged."""
    return context_mgr.get_workspace_changes(
        client_id=client_id,
        since_cursor=since_cursor,
        limit=limit,
        include_details=include_details,
        path_filter=path_filter,
    )


# Tool 3
@app.get("/api/get_file_context", summary="Get File Context")
def api_get_file_context(
    file_path: str = Query(..., description="Relative path within workspace"),
    start_line: Optional[int] = Query(None, description="Starting line (1-indexed)"),
    end_line: Optional[int] = Query(None, description="Ending line (1-indexed)"),
):
    """Safely retrieve validated file content with line ranges and secret redaction."""
    return context_mgr.get_file_context(file_path=file_path, start_line=start_line, end_line=end_line)


# Tool 4
@app.get("/api/search_workspace", summary="Search Workspace")
def api_search_workspace(
    query: str = Query(..., description="Search term or symbol"),
    search_type: str = Query("code", description="'code' or 'symbol'"),
    max_results: int = Query(10, description="Max results"),
):
    """Search workspace files for code, symbols, or documentation matching query."""
    return context_mgr.search_workspace(query=query, search_type=search_type, max_results=max_results)


# Tool 5
@app.get("/api/get_feature_status", summary="Get Feature Status")
def api_get_feature_status(
    feature_name: str = Query(..., description="Name of the feature to inspect")
):
    """Determine verified implementation status of a specific named feature."""
    return context_mgr.get_feature_status(feature_name=feature_name)


# Tool 6
@app.get("/api/get_phase_status", summary="Get Phase Status")
def api_get_phase_status():
    """Retrieve project roadmap, phase progress, and remaining acceptance criteria."""
    return context_mgr.get_phase_status()


# Tool 7
@app.post("/api/acknowledge_workspace_changes", summary="Acknowledge Workspace Changes")
def api_acknowledge_workspace_changes(body: AcknowledgeRequest):
    """Record that specific changes have been delivered and processed by client_id."""
    return context_mgr.acknowledge_workspace_changes(
        client_id=body.client_id,
        change_ids=body.change_ids,
        cursor=body.cursor,
    )


# Tool 8
@app.post("/api/record_phase_event", summary="Record Phase Event")
def api_record_phase_event(body: PhaseEventRequest):
    """Record explicit phase transitions and user-confirmed milestones."""
    return context_mgr.record_phase_event(
        phase_name=body.phase_name,
        event_type=body.event_type,
        evidence=body.evidence,
        notes=body.notes,
    )


# Tool 9
@app.get("/api/generate_context_pack", summary="Generate Context Pack")
def api_generate_context_pack(
    client_id: str = Query("chatgpt", description="Logical client ID"),
    focus_task: Optional[str] = Query(None, description="Optional task focus"),
    output_format: str = Query("markdown", description="'markdown' or 'json'"),
):
    """Generate a self-contained context pack for a new or existing AI conversation."""
    return context_mgr.generate_context_pack(
        client_id=client_id,
        focus_task=focus_task,
        output_format=output_format,
    )


# Tool 10
@app.post("/api/rescan_workspace", summary="Rescan Workspace")
def api_rescan_workspace(force_full: bool = Body(False, embed=True)):
    """Request an explicit refresh of the workspace index and change detection."""
    return context_mgr.rescan_workspace(force_full=force_full)


# Backward compatibility shortcuts
@app.get("/get_workspace_summary", include_in_schema=False)
def get_workspace_summary_compat():
    ctx = context_mgr.get_project_context(client_id="chatgpt", detail_level="detailed")
    return JSONResponse(content={"summary": ctx.get("detailed_markdown", "")})


@app.get("/get_workspace_delta", include_in_schema=False)
def get_workspace_delta_compat():
    chgs = context_mgr.get_workspace_changes(client_id="chatgpt", limit=50)
    if not chgs.get("changes"):
        return JSONResponse(content={"delta": "No changes detected"})
    diff_lines = []
    for c in chgs["changes"]:
        diff_lines.append(f"# File: {c['file_path']} [{c['change_type']}]\n{c.get('diff_snippet', '')}")
    return JSONResponse(content={"delta": "\n\n".join(diff_lines)})


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="Run Workspace Intelligence HTTP Server")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8000, help="Bind port (default: 8000)")
    args = parser.parse_args()

    print(f"Starting Workspace Intelligence HTTP Server on http://{args.host}:{args.port}")
    uvicorn.run(app, host=args.host, port=args.port)
