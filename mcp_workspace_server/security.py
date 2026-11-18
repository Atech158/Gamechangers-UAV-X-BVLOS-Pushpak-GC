"""
Security and validation module for Workspace MCP Server.
Prevents path traversal, symlink escapes, and redacts sensitive credentials.
"""

from __future__ import annotations
import os
import re
from pathlib import Path
from typing import Optional, Tuple

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG


class SecurityError(Exception):
    """Raised when security boundaries are violated."""
    pass


class SecurityManager:
    """Enforces workspace boundaries and content sanitization."""

    def __init__(self, config: ServerConfig = DEFAULT_CONFIG):
        self.config = config
        self.workspace_root = config.workspace_root.resolve()

    def validate_and_resolve_path(self, relative_or_absolute_path: str) -> Path:
        """
        Validates that a path resides strictly within the workspace root.
        Rejects directory traversal (e.g. '../'), absolute escapes, and symlink escapes.
        """
        if not relative_or_absolute_path or not relative_or_absolute_path.strip():
            raise SecurityError("File path cannot be empty.")

        raw_path = Path(relative_or_absolute_path)
        if raw_path.is_absolute():
            target_path = raw_path
        else:
            target_path = self.workspace_root / raw_path

        try:
            resolved_path = target_path.resolve()
        except Exception as e:
            raise SecurityError(f"Invalid path representation: {e}")

        # Ensure the resolved path is within the workspace root
        try:
            resolved_path.relative_to(self.workspace_root)
        except ValueError:
            raise SecurityError(f"Access denied: '{relative_or_absolute_path}' points outside workspace root '{self.workspace_root}'.")

        # Check if any parent directory is in ignored directories
        parts = resolved_path.relative_to(self.workspace_root).parts
        for part in parts:
            if part in self.config.ignored_directories:
                raise SecurityError(f"Access denied: directory '{part}' is restricted.")

        # Check against ignored file patterns
        filename = resolved_path.name
        for pattern in self.config.ignored_file_patterns:
            if re.match(pattern, filename):
                raise SecurityError(f"Access denied: file pattern '{filename}' is restricted.")

        return resolved_path

    def is_path_safe(self, path: Path) -> bool:
        """Non-raising safety check for scanner traversal."""
        try:
            resolved = path.resolve()
            resolved.relative_to(self.workspace_root)
            parts = resolved.relative_to(self.workspace_root).parts
            for part in parts:
                if part in self.config.ignored_directories:
                    return False
            for pattern in self.config.ignored_file_patterns:
                if re.match(pattern, resolved.name):
                    return False
            return True
        except (ValueError, Exception):
            return False

    def redact_secrets(self, content: str) -> str:
        """Redacts API keys, tokens, passwords, and private secrets from text content."""
        if not content:
            return ""

        redacted = content
        for pattern in self.config.secret_patterns:
            def _repl(match):
                full_match = match.group(0)
                if len(match.groups()) >= 2:
                    key_part = match.group(1)
                    return f"{key_part}='[REDACTED_SECRET]'"
                return "[REDACTED_SECRET]"
            redacted = pattern.sub(_repl, redacted)
        return redacted

    def safe_read_file(self, file_path: Path, start_line: Optional[int] = None, end_line: Optional[int] = None) -> Tuple[str, int, bool]:
        """
        Safely reads file content with bounded size and secret redaction.
        Returns: (content_str, total_lines, is_truncated)
        """
        if not file_path.is_file():
            raise FileNotFoundError(f"File not found: {file_path}")

        file_size = file_path.stat().st_size
        if file_size > self.config.max_file_read_bytes:
            # Read first bounded chunk
            with open(file_path, "r", encoding="utf-8", errors="replace") as f:
                content = f.read(self.config.max_file_read_bytes)
            redacted = self.redact_secrets(content)
            return redacted + f"\n\n... [TRUNCATED: file size {file_size} bytes exceeds limit {self.config.max_file_read_bytes} bytes] ...", 0, True

        with open(file_path, "r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()

        total_lines = len(lines)
        if start_line is not None or end_line is not None:
            s_idx = max(0, (start_line - 1)) if start_line else 0
            e_idx = min(total_lines, end_line) if end_line else total_lines
            selected_lines = lines[s_idx:e_idx]
            content = "".join(selected_lines)
            is_truncated = (s_idx > 0 or e_idx < total_lines)
        else:
            content = "".join(lines)
            is_truncated = False

        redacted = self.redact_secrets(content)
        return redacted, total_lines, is_truncated
