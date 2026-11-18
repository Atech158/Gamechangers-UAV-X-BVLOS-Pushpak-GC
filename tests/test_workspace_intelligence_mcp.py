"""
Comprehensive Automated Test Suite for Shared Workspace Intelligence MCP Server.
Tests: Workspace scanning, change detection, per-client cursor isolation,
acknowledgement idempotency, context generation, security validation, and MCP tools.
"""

import pytest
import os
import shutil
import tempfile
import time
from pathlib import Path

from mcp_workspace_server.config import ServerConfig
from mcp_workspace_server.security import SecurityManager, SecurityError
from mcp_workspace_server.db import ContextDatabase
from mcp_workspace_server.context_manager import ContextManager


@pytest.fixture
def temp_workspace():
    """Creates a temporary workspace fixture for clean isolated testing."""
    temp_dir = Path(tempfile.mkdtemp(prefix="mcp_test_ws_"))
    
    # Setup mock structure
    (temp_dir / "src" / "sample").mkdir(parents=True)
    (temp_dir / "config").mkdir(parents=True)
    (temp_dir / "docs").mkdir(parents=True)
    (temp_dir / "tests").mkdir(parents=True)
    
    # Create initial files
    (temp_dir / "src" / "sample" / "main.py").write_text("class DroneController:\n    def launch(self):\n        pass\n")
    (temp_dir / "config" / "settings.yaml").write_text("arena: 1000x1000\nmax_speed: 5.0\n")
    (temp_dir / "docs" / "architecture.md").write_text("# Drone Architecture\nDescribes mesh routing and safety.\n")
    (temp_dir / "tests" / "test_main.py").write_text("def test_launch():\n    assert True\n")
    
    # Secret file to test security
    (temp_dir / ".env").write_text("OPENAI_API_KEY=sk-testsecret1234567890\n")
    
    db_path = temp_dir / ".mcp_context" / "test_context.db"
    config = ServerConfig(workspace_root=temp_dir, db_path=db_path, project_name="TEST-UAV")
    
    yield config, temp_dir
    
    # Cleanup
    shutil.rmtree(temp_dir, ignore_errors=True)


# =============================================================================
# 1. SECURITY & VALIDATION TESTS
# =============================================================================
def test_path_traversal_prevention(temp_workspace):
    config, temp_dir = temp_workspace
    sec = SecurityManager(config)

    # Valid relative path
    valid_p = sec.validate_and_resolve_path("src/sample/main.py")
    assert valid_p.is_file()

    # Traversal attempts
    with pytest.raises(SecurityError):
        sec.validate_and_resolve_path("../../../etc/passwd")

    with pytest.raises(SecurityError):
        sec.validate_and_resolve_path("/etc/shadow")

    # Restricted directory (.env / ignored)
    with pytest.raises(SecurityError):
        sec.validate_and_resolve_path(".env")


def test_secret_redaction(temp_workspace):
    config, _ = temp_workspace
    sec = SecurityManager(config)

    raw_code = "api_key = 'sk-abcdef1234567890abcdef1234567890'\npassword = 'SuperSecretPassword123!'\n"
    redacted = sec.redact_secrets(raw_code)
    assert "sk-abcdef" not in redacted
    assert "SuperSecretPassword" not in redacted
    assert "[REDACTED_SECRET]" in redacted


# =============================================================================
# 2. WORKSPACE SCANNING & CHANGE DETECTION TESTS
# =============================================================================
def test_initial_indexing_and_rescan(temp_workspace):
    config, temp_dir = temp_workspace
    ctx = ContextManager(config)

    # Initial scan should index 4 safe files (excluding .env)
    all_files = ctx.db.get_all_files()
    assert len(all_files) == 4
    assert "src/sample/main.py" in all_files
    assert ".env" not in all_files

    # File Creation Test
    new_file = temp_dir / "src" / "sample" / "relay.py"
    new_file.write_text("class RelayNode:\n    def forward_packet(self):\n        pass\n")

    rescan_res = ctx.rescan_workspace()
    assert rescan_res["created_count"] == 1
    assert "src/sample/relay.py" in ctx.db.get_all_files()

    # File Modification Test
    new_file.write_text("class RelayNode:\n    def forward_packet(self):\n        return True\n    def get_route(self):\n        pass\n")
    rescan_mod = ctx.rescan_workspace()
    assert rescan_mod["modified_count"] == 1

    # File Deletion Test
    new_file.unlink()
    rescan_del = ctx.rescan_workspace()
    assert rescan_del["deleted_count"] == 1
    assert "src/sample/relay.py" not in ctx.db.get_all_files()


# =============================================================================
# 3. PER-CLIENT CHANGE DELIVERY & ACKNOWLEDGEMENT (CRITICAL REQUIREMENT)
# =============================================================================
def test_client_isolated_change_delivery(temp_workspace):
    config, temp_dir = temp_workspace
    ctx = ContextManager(config)

    # Make a file edit to generate a change batch
    target = temp_dir / "src" / "sample" / "main.py"
    target.write_text("class DroneController:\n    def launch(self):\n        return 'Airborne'\n")
    ctx.rescan_workspace()

    # ChatGPT requests changes
    chatgpt_changes = ctx.get_workspace_changes(client_id="chatgpt")
    assert chatgpt_changes["total_unacknowledged"] >= 1
    ch_id = chatgpt_changes["changes"][0]["change_id"]

    # Claude also requests changes independently
    claude_changes = ctx.get_workspace_changes(client_id="claude")
    assert claude_changes["total_unacknowledged"] >= 1
    assert claude_changes["changes"][0]["change_id"] == ch_id

    # ChatGPT acknowledges the change
    ack_res = ctx.acknowledge_workspace_changes(client_id="chatgpt", change_ids=[ch_id])
    assert ack_res["status"] == "SUCCESS"

    # Next ChatGPT request must NOT receive the acknowledged change
    chatgpt_next = ctx.get_workspace_changes(client_id="chatgpt")
    assert not any(c["change_id"] == ch_id for c in chatgpt_next["changes"])

    # Claude HAS NOT acknowledged yet -> Claude MUST still receive it
    claude_check = ctx.get_workspace_changes(client_id="claude")
    assert any(c["change_id"] == ch_id for c in claude_check["changes"])

    # Claude now acknowledges
    ctx.acknowledge_workspace_changes(client_id="claude", change_ids=[ch_id])
    claude_next = ctx.get_workspace_changes(client_id="claude")
    assert not any(c["change_id"] == ch_id for c in claude_next["changes"])


def test_acknowledgement_idempotency(temp_workspace):
    config, temp_dir = temp_workspace
    ctx = ContextManager(config)

    target = temp_dir / "config" / "settings.yaml"
    target.write_text("arena: 1000x1000\nmax_speed: 4.8\n")
    ctx.rescan_workspace()

    chgs = ctx.get_workspace_changes(client_id="chatgpt")
    ch_id = chgs["changes"][0]["change_id"]

    # Acknowledge multiple times
    res1 = ctx.acknowledge_workspace_changes(client_id="chatgpt", change_ids=[ch_id])
    res2 = ctx.acknowledge_workspace_changes(client_id="chatgpt", change_ids=[ch_id])

    assert res1["status"] == "SUCCESS"
    assert res2["status"] == "SUCCESS"
    assert res1["acknowledged_count"] == res2["acknowledged_count"]


# =============================================================================
# 4. CONTEXT GENERATION & MCP TOOLS
# =============================================================================
def test_project_context_tools(temp_workspace):
    config, _ = temp_workspace
    ctx = ContextManager(config)

    # Tool 1: Compact and Detailed
    compact = ctx.get_project_context(client_id="chatgpt", detail_level="compact")
    assert compact["project_name"] == "TEST-UAV"
    assert "Initial ingest complete" in compact["note"]

    detailed = ctx.get_project_context(client_id="chatgpt", detail_level="detailed")
    assert "detailed_markdown" in detailed
    assert "TEST-UAV" in detailed["detailed_markdown"]

    # Tool 3: Get File Context
    file_ctx = ctx.get_file_context("src/sample/main.py", start_line=1, end_line=3)
    assert "DroneController" in file_ctx["content"]
    assert file_ctx["is_truncated"] is False

    # Tool 4: Search Workspace
    search_res = ctx.search_workspace(query="DroneController", search_type="code")
    assert search_res["total_matches"] >= 1
    assert any("main.py" in r["file_path"] for r in search_res["results"])

    # Tool 5: Get Feature Status
    feat_stat = ctx.get_feature_status("MAVSDK Flight Controller Interface")
    assert feat_stat["status"] in ("IMPLEMENTED", "IN_PROGRESS")

    # Unknown feature test
    unknown_feat = ctx.get_feature_status("NonExistentTeleportationFeature")
    assert unknown_feat["status"] == "UNKNOWN"
    assert unknown_feat["verified"] is False

    # Tool 6: Phase Status
    phase_stat = ctx.get_phase_status()
    assert "current_phase" in phase_stat
    assert len(phase_stat["roadmap"]) >= 4

    # Tool 8: Record Phase Event
    ev_res = ctx.record_phase_event(
        phase_name="Phase 2",
        event_type="MILESTONE_COMPLETE",
        evidence="All 8 pytest tests passed in test_phase2_dtn_routing.py",
        notes="Verified store and forward routing",
    )
    assert ev_res["status"] == "RECORDED"

    # Tool 9: Generate Context Pack
    pack = ctx.generate_context_pack(client_id="chatgpt", focus_task="Verify Phase 2 routing")
    assert "context_pack" in pack
    assert "Verify Phase 2 routing" in pack["context_pack"]


# =============================================================================
# 5. PERSISTENCE ACROSS RESTARTS
# =============================================================================
def test_persistence_across_restarts(temp_workspace):
    config, temp_dir = temp_workspace
    
    # Session 1: Make edit and acknowledge
    ctx1 = ContextManager(config)
    (temp_dir / "src" / "sample" / "main.py").write_text("class DroneController:\n    # v2\n    pass\n")
    ctx1.rescan_workspace()
    chgs = ctx1.get_workspace_changes(client_id="chatgpt")
    ch_id = chgs["changes"][0]["change_id"]
    ctx1.acknowledge_workspace_changes(client_id="chatgpt", change_ids=[ch_id])

    # Session 2: Instantiate new ContextManager pointing to same DB (simulating restart)
    ctx2 = ContextManager(config)
    chatgpt_chgs2 = ctx2.get_workspace_changes(client_id="chatgpt")
    assert not any(c["change_id"] == ch_id for c in chatgpt_chgs2["changes"])

    claude_chgs2 = ctx2.get_workspace_changes(client_id="claude")
    assert any(c["change_id"] == ch_id for c in claude_chgs2["changes"])
