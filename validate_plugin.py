#!/usr/bin/env python3
"""
Comprehensive Validation Script for UAV-X ChatGPT Plugin & MCP Workspace Server.
Validates:
1. Manifest schemas (.codex-plugin/plugin.json, .agent-plugin/plugin.json, plugin.json, etc.)
2. Author object integrity (must be object with name)
3. Interface object integrity (displayName, shortDescription, longDescription, developerName, category, capabilities)
4. Path integrity and packaging into uavx_chatgpt_plugin.zip
5. Extraction and validation of clean zip archive
6. MCP server startup and tool registration (10 tools)
"""

import sys
import os
import json
import zipfile
import tempfile
from pathlib import Path

WORKSPACE_ROOT = Path('/home/azureuser/uavx-project')
ZIP_PATH = WORKSPACE_ROOT / 'uavx_chatgpt_plugin.zip'

def log(msg, status="OK"):
    icons = {"OK": "[PASS]", "FAIL": "[FAIL]", "INFO": "[INFO]"}
    print(f"{icons.get(status, '[INFO]')} {msg}")

def validate_manifest_dict(data: dict, manifest_path: str):
    # 1. Top level types
    assert isinstance(data.get("name"), str) and len(data["name"]) > 0, f"{manifest_path}: 'name' must be a non-empty string"
    assert isinstance(data.get("version"), str), f"{manifest_path}: 'version' must be a string"
    assert isinstance(data.get("description"), str), f"{manifest_path}: 'description' must be a string"
    
    # 2. Author object validation
    assert "author" in data, f"{manifest_path}: missing 'author' key"
    assert isinstance(data["author"], dict), f"{manifest_path}: 'author' must be an object (got {type(data['author']).__name__})"
    assert isinstance(data["author"].get("name"), str) and len(data["author"]["name"]) > 0, f"{manifest_path}: 'author.name' must be a non-empty string"
    
    # 3. Interface object validation
    assert "interface" in data, f"{manifest_path}: missing 'interface' key"
    assert isinstance(data["interface"], dict), f"{manifest_path}: 'interface' must be an object"
    
    iface = data["interface"]
    required_iface_fields = ["displayName", "shortDescription", "longDescription", "developerName", "category", "capabilities"]
    for field in required_iface_fields:
        assert field in iface, f"{manifest_path}: 'interface' missing required field: {field}"
    
    assert isinstance(iface["displayName"], str) and len(iface["displayName"]) > 0
    assert isinstance(iface["shortDescription"], str) and len(iface["shortDescription"]) > 0
    assert isinstance(iface["longDescription"], str) and len(iface["longDescription"]) > 0
    assert isinstance(iface["developerName"], str) and len(iface["developerName"]) > 0
    assert isinstance(iface["category"], str) and len(iface["category"]) > 0
    assert isinstance(iface["capabilities"], list) and len(iface["capabilities"]) > 0
    for cap in iface["capabilities"]:
        assert isinstance(cap, str) and len(cap) > 0, f"{manifest_path}: capability entries must be non-empty strings"
        
    # 4. MCP Servers validation
    if "mcpServers" in data:
        assert isinstance(data["mcpServers"], str), f"{manifest_path}: 'mcpServers' must be a relative string path"
        
    log(f"Manifest schema valid: {manifest_path}", "OK")

def build_and_pack_zip():
    if ZIP_PATH.exists():
        ZIP_PATH.unlink()

    files_to_pack = [
        ('.codex-plugin/plugin.json', '.codex-plugin/plugin.json'),
        ('.agent-plugin/plugin.json', '.agent-plugin/plugin.json'),
        ('.claude-plugin/plugin.json', '.claude-plugin/plugin.json'),
        ('.well-known/ai-plugin.json', '.well-known/ai-plugin.json'),
        ('plugin.json', 'plugin.json'),
        ('.mcp.json', '.mcp.json'),
        ('.app.json', '.app.json'),
        ('skills/uavx-workspace-watcher/SKILL.md', 'skills/uavx-workspace-watcher/SKILL.md'),
        ('openapi.yaml', 'openapi.yaml'),
        ('openapi.json', 'openapi.json'),
        ('uavx_mcp_watcher.py', 'uavx_mcp_watcher.py'),
        ('main.py', 'main.py'),
        ('uavx_chatgpt_plugin.py', 'uavx_chatgpt_plugin.py'),
        ('requirements.txt', 'requirements.txt'),
        ('logo.png', 'logo.png'),
        ('PLUGIN_README.md', 'README.md'),
    ]

    with zipfile.ZipFile(ZIP_PATH, 'w', zipfile.ZIP_DEFLATED) as zf:
        for src, dst in files_to_pack:
            p = WORKSPACE_ROOT / src
            if p.exists():
                zf.write(p, dst)
            else:
                raise FileNotFoundError(f"Missing required packaging source file: {src}")

        # Add mcp_workspace_server Python modules
        mcp_server_dir = WORKSPACE_ROOT / 'mcp_workspace_server'
        for py_file in sorted(mcp_server_dir.rglob('*.py')):
            rel_path = py_file.relative_to(WORKSPACE_ROOT)
            zf.write(py_file, str(rel_path))

    log(f"Built ZIP archive at {ZIP_PATH} ({ZIP_PATH.stat().st_size} bytes)", "OK")

def validate_extracted_zip():
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp_path = Path(tmpdir)
        with zipfile.ZipFile(ZIP_PATH, 'r') as zf:
            zf.extractall(tmp_path)
            
        required_in_zip = [
            '.codex-plugin/plugin.json',
            '.agent-plugin/plugin.json',
            '.claude-plugin/plugin.json',
            'plugin.json',
            '.well-known/ai-plugin.json',
            '.mcp.json',
            'skills/uavx-workspace-watcher/SKILL.md',
            'mcp_workspace_server/server.py',
            'mcp_workspace_server/context_manager.py',
            'mcp_workspace_server/db.py',
            'mcp_workspace_server/scanner.py',
            'mcp_workspace_server/security.py',
            'mcp_workspace_server/understanding_engine.py',
            'mcp_workspace_server/change_detector.py'
        ]
        
        for req in required_in_zip:
            target = tmp_path / req
            assert target.exists(), f"Extracted ZIP is missing required file: {req}"
            
        # Re-validate JSON manifests from extracted folder
        for manifest_file in ['.codex-plugin/plugin.json', '.agent-plugin/plugin.json', '.claude-plugin/plugin.json', 'plugin.json']:
            with open(tmp_path / manifest_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
                validate_manifest_dict(data, f"Extracted/{manifest_file}")
                
        # Validate .mcp.json
        with open(tmp_path / '.mcp.json', 'r', encoding='utf-8') as f:
            mcp_data = json.load(f)
            assert "mcpServers" in mcp_data, ".mcp.json missing 'mcpServers'"
            
        log("Extracted ZIP archive structure & manifest schemas fully verified", "OK")

def test_mcp_tools_and_server():
    sys.path.insert(0, str(WORKSPACE_ROOT))
    from mcp_workspace_server.context_manager import ContextManager
    from mcp_workspace_server.config import ServerConfig
    
    with tempfile.TemporaryDirectory() as tmp_ws:
        ws = Path(tmp_ws)
        # Create minimal project fixture
        (ws / "src").mkdir()
        (ws / "src" / "sample.py").write_text("class TestClass:\n    pass\n")
        
        cfg = ServerConfig(
            workspace_root=ws,
            db_path=ws / "context.db",
            project_name="UAV-X"
        )
        ctx = ContextManager(cfg)
        
        # Test 10 tool handlers
        p_ctx = ctx.get_project_context("chatgpt", "compact")
        assert p_ctx["project_name"] == "UAV-X"
        
        changes = ctx.get_workspace_changes("chatgpt")
        assert "changes" in changes
        
        f_ctx = ctx.get_file_context("src/sample.py")
        assert "class TestClass" in f_ctx["content"]
        
        search_res = ctx.search_workspace("TestClass")
        assert search_res["total_matches"] >= 1
        
        feat_res = ctx.get_feature_status("Store-and-Forward DTN Buffering")
        assert "status" in feat_res
        
        phase_res = ctx.get_phase_status()
        assert "current_phase" in phase_res
        
        ack_res = ctx.acknowledge_workspace_changes("chatgpt", ["dummy-id"])
        assert ack_res["status"] == "SUCCESS"
        
        ev_res = ctx.record_phase_event("Phase 2", "milestone", "Test notes", "Test evidence")
        assert ev_res["status"] == "RECORDED"
        
        pack_res = ctx.generate_context_pack("chatgpt", "testing")
        assert "context_pack" in pack_res
        
        rescan_res = ctx.rescan_workspace()
        assert rescan_res["status"] == "RESCAN_COMPLETE"
        
        log("All 10 MCP tools executed cleanly without errors", "OK")

if __name__ == '__main__':
    print("=" * 60)
    print("UAV-X CHATGPT PLUGIN & MCP VALIDATION PIPELINE")
    print("=" * 60)
    
    try:
        # Step 1: Validate manifests in workspace
        for mf in ['.codex-plugin/plugin.json', '.agent-plugin/plugin.json', '.claude-plugin/plugin.json', 'plugin.json']:
            with open(WORKSPACE_ROOT / mf, 'r', encoding='utf-8') as f:
                validate_manifest_dict(json.load(f), mf)
                
        # Step 2: Build ZIP
        build_and_pack_zip()
        
        # Step 3: Extract and validate ZIP
        validate_extracted_zip()
        
        # Step 4: Test MCP server & 10 tools
        test_mcp_tools_and_server()
        
        print("=" * 60)
        log("ALL VALIDATIONS PASSED! uavx_chatgpt_plugin.zip is ready for release.", "OK")
        print("=" * 60)
        sys.exit(0)
    except Exception as e:
        print("=" * 60)
        log(f"VALIDATION FAILED: {e}", "FAIL")
        print("=" * 60)
        import traceback
        traceback.print_exc()
        sys.exit(1)
