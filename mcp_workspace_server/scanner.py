"""
Workspace Scanner & Fingerprinter for Workspace Intelligence MCP Server.
Computes SHA-256 fingerprints, extracts Python AST symbols, and detects file state changes.
"""

from __future__ import annotations
import ast
import hashlib
import os
import time
from pathlib import Path
from typing import Dict, List, Tuple, Optional, Any, Set

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.security import SecurityManager
from mcp_workspace_server.db import FileRecord


def compute_sha256(file_path: Path) -> str:
    """Compute SHA-256 hash of a file's contents."""
    hasher = hashlib.sha256()
    with open(file_path, "rb") as f:
        while chunk := f.read(65536):
            hasher.update(chunk)
    return hasher.hexdigest()


def categorize_file(rel_path: str) -> str:
    """Categorize file by role and path structure."""
    path_lower = rel_path.lower()
    if path_lower.startswith("tests/") or "test_" in path_lower or "_test.py" in path_lower:
        return "TEST"
    if path_lower.startswith("src/") or path_lower.endswith(".py"):
        return "SOURCE"
    if path_lower.startswith("config/") or path_lower.endswith((".yaml", ".yml", ".toml", ".json", ".config", ".sdf")):
        return "CONFIG"
    if path_lower.startswith("docs/") or path_lower.endswith((".md", ".txt", ".rst")):
        return "DOCUMENTATION"
    if path_lower.startswith("scripts/") or path_lower.endswith((".sh", ".bash")):
        return "SCRIPT"
    return "ASSET"


def extract_python_symbols(file_path: Path) -> str:
    """Extract top-level classes, functions, and docstrings via AST parsing."""
    if not file_path.name.endswith(".py"):
        return ""

    try:
        with open(file_path, "r", encoding="utf-8", errors="replace") as f:
            code = f.read()
        tree = ast.parse(code)
    except Exception:
        return ""

    classes = []
    functions = []
    for node in tree.body:
        if isinstance(node, ast.ClassDef):
            methods = [n.name for n in node.body if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]
            classes.append(f"class {node.name}(methods: {', '.join(methods[:6])})")
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            functions.append(f"def {node.name}()")

    summary_parts = []
    if classes:
        summary_parts.append(f"Classes: {'; '.join(classes)}")
    if functions:
        summary_parts.append(f"Functions: {', '.join(functions)}")
    return " | ".join(summary_parts)


class WorkspaceScanner:
    """Scans the configured workspace root and identifies file changes."""

    def __init__(self, config: ServerConfig = DEFAULT_CONFIG, security: Optional[SecurityManager] = None):
        self.config = config
        self.security = security or SecurityManager(config)
        self.workspace_root = config.workspace_root.resolve()

    def scan_workspace(self) -> Dict[str, FileRecord]:
        """Performs a full filesystem walk of approved workspace files."""
        records: Dict[str, FileRecord] = {}
        now_ts = time.time()

        for root, dirs, files in os.walk(self.workspace_root):
            # Prune ignored directories in-place
            dirs[:] = [d for d in dirs if d not in self.config.ignored_directories and not d.startswith(".")]

            for fname in files:
                full_path = Path(root) / fname
                if not self.security.is_path_safe(full_path):
                    continue

                try:
                    rel_path = str(full_path.relative_to(self.workspace_root))
                    stat = full_path.stat()
                    content_hash = compute_sha256(full_path)
                    category = categorize_file(rel_path)
                    ast_summary = extract_python_symbols(full_path)

                    records[rel_path] = FileRecord(
                        rel_path=rel_path,
                        content_hash=content_hash,
                        size_bytes=stat.st_size,
                        mtime=stat.st_mtime,
                        category=category,
                        ast_summary=ast_summary,
                        last_scanned=now_ts,
                    )
                except (OSError, ValueError):
                    continue

        return records

    def detect_changes(
        self,
        previous_files: Dict[str, FileRecord],
        current_files: Dict[str, FileRecord]
    ) -> Tuple[List[FileRecord], List[FileRecord], List[str]]:
        """
        Compares previous and current scans to detect:
        - created: List of newly added FileRecords
        - modified: List of updated FileRecords (hash mismatch)
        - deleted: List of relative paths no longer present
        """
        created: List[FileRecord] = []
        modified: List[FileRecord] = []
        deleted: List[str] = []

        prev_paths = set(previous_files.keys())
        curr_paths = set(current_files.keys())

        # Created
        for p in curr_paths - prev_paths:
            created.append(current_files[p])

        # Deleted
        for p in prev_paths - curr_paths:
            deleted.append(p)

        # Modified
        for p in curr_paths & prev_paths:
            if current_files[p].content_hash != previous_files[p].content_hash:
                modified.append(current_files[p])

        return created, modified, deleted
