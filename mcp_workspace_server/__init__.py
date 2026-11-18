"""
Shared Workspace Intelligence MCP Server Package.
Connects ChatGPT, Claude, and Gemini to Antigravity Workspaces.
"""

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.security import SecurityManager, SecurityError
from mcp_workspace_server.db import ContextDatabase
from mcp_workspace_server.scanner import WorkspaceScanner
from mcp_workspace_server.change_detector import ChangeDetector
from mcp_workspace_server.understanding_engine import ProjectUnderstandingEngine
from mcp_workspace_server.context_manager import ContextManager

__all__ = [
    "ServerConfig",
    "DEFAULT_CONFIG",
    "SecurityManager",
    "SecurityError",
    "ContextDatabase",
    "WorkspaceScanner",
    "ChangeDetector",
    "ProjectUnderstandingEngine",
    "ContextManager",
]
