"""
Configuration module for Shared Workspace Intelligence MCP Server.
"""

from __future__ import annotations
import os
from pathlib import Path
from dataclasses import dataclass, field
from typing import List, Set, Pattern
import re


@dataclass
class ServerConfig:
    workspace_root: Path = field(
        default_factory=lambda: Path(os.getenv("WORKSPACE_ROOT", "/home/azureuser/uavx-project")).resolve()
    )
    db_path: Path = field(
        default_factory=lambda: Path(os.getenv("MCP_DB_PATH", "/home/azureuser/uavx-project/.mcp_context/workspace_context.db")).resolve()
    )
    project_name: str = "UAV-X"
    max_file_read_bytes: int = 500 * 1024  # 500 KB limit per file
    max_search_results: int = 25
    batch_window_seconds: float = 3.0

    # Denylist directories (never scan or expose)
    ignored_directories: Set[str] = field(
        default_factory=lambda: {
            ".git",
            "__pycache__",
            "venv",
            "uavx-env",
            ".venv",
            "node_modules",
            ".pytest_cache",
            ".mypy_cache",
            ".idea",
            ".vscode",
            ".mcp_context",
        }
    )

    # Denylist file patterns
    ignored_file_patterns: List[str] = field(
        default_factory=lambda: [
            r"^\.env.*",
            r".*\.pyc$",
            r".*\.pyo$",
            r".*\.zip$",
            r".*\.tar\.gz$",
            r".*\.mp4$",
            r".*\.mcap$",
            r".*\.webm$",
            r".*\.sqlite3?$",
            r".*\.log$",
            r".*id_rsa.*",
            r".*\.pem$",
            r".*\.key$",
            r".*\.pfx$",
        ]
    )

    # Secret and credential regexes for redaction
    secret_patterns: List[Pattern] = field(
        default_factory=lambda: [
            re.compile(r"(?i)(api[_-]?key|secret|password|token|bearer|auth|access[_-]?token)\s*[:=]\s*['\"]?([A-Za-z0-9_\-\.\/+=]{8,})['\"]?"),
            re.compile(r"(?i)(AKIA[0-9A-Z]{16})"),  # AWS Access Key
            re.compile(r"(?i)ghp_[A-Za-z0-9]{36}"),   # GitHub Token
            re.compile(r"(?i)xox[baprs]-[0-9a-zA-Z]{10,48}"), # Slack Token
            re.compile(r"(?i)eyJ[A-Za-z0-9-_=]+\.[A-Za-z0-9-_=]+\.?[A-Za-z0-9-_.+/=]*"), # JWT
        ]
    )


# Global default configuration instance
DEFAULT_CONFIG = ServerConfig()
