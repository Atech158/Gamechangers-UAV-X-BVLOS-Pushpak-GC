"""
Change Detector & Batching Engine for Workspace Intelligence MCP Server.
Groups file modifications into logical batches and analyzes behavioral impacts.
"""

from __future__ import annotations
import difflib
import subprocess
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple, Any

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.db import FileRecord, ChangeRecord, ChangeBatchRecord


class ChangeDetector:
    """Detects, batches, and analyzes changes across scans."""

    def __init__(self, config: ServerConfig = DEFAULT_CONFIG):
        self.config = config
        self.workspace_root = config.workspace_root.resolve()

    def get_git_diff_for_file(self, rel_path: str) -> str:
        """Attempts to retrieve git diff HEAD for a specific file."""
        try:
            res = subprocess.run(
                ["git", "diff", "HEAD", "--", rel_path],
                capture_output=True,
                text=True,
                cwd=str(self.workspace_root),
                timeout=5,
            )
            if res.returncode == 0 and res.stdout.strip():
                return res.stdout.strip()[:2000]  # bounded snippet
        except Exception:
            pass
        return ""

    def analyze_change(
        self,
        rel_path: str,
        change_type: str,
        category: str,
        current_record: Optional[FileRecord],
        previous_record: Optional[FileRecord]
    ) -> ChangeRecord:
        """Analyzes a file change to generate a technical summary, affected symbols, and regression checks."""
        now_ts = time.time()
        change_id = f"CHG_{int(now_ts * 1000)%1000000:06d}_{hash(rel_path) % 10000:04d}"

        symbols_affected = []
        if current_record and current_record.ast_summary:
            symbols_affected.append(current_record.ast_summary)
        elif previous_record and previous_record.ast_summary:
            symbols_affected.append(f"Previously: {previous_record.ast_summary}")

        potential_regressions = []
        if category == "SOURCE":
            if "orchestrator" in rel_path:
                potential_regressions.append("State machine transitions or loop timing in SwarmOrchestrator")
            if "relay" in rel_path or "dtn" in rel_path:
                potential_regressions.append("Routing convergence, packet loss rate, or ACK purge logic")
            if "safety" in rel_path:
                potential_regressions.append("Geofence thresholds, battery critical limits, or separation gates")
            if "flight" in rel_path or "mavsdk" in rel_path:
                potential_regressions.append("Offboard control setpoints or MAVSDK telemetry synchronization")
        elif category == "CONFIG":
            potential_regressions.append("Mission timing deadlines or fleet YAML schema mismatches")

        diff_snippet = self.get_git_diff_for_file(rel_path) if change_type != "DELETED" else "File deleted"

        summary = f"{change_type} {category} file '{rel_path}'"
        if symbols_affected:
            summary += f" ({symbols_affected[0][:80]}...)"

        return ChangeRecord(
            change_id=change_id,
            batch_id="",  # will be set on batch creation
            rel_path=rel_path,
            change_type=change_type,
            category=category,
            summary=summary,
            symbols_affected=symbols_affected,
            potential_regressions=potential_regressions,
            diff_snippet=diff_snippet,
            timestamp=now_ts,
        )

    def create_batch(
        self,
        created: List[FileRecord],
        modified: List[FileRecord],
        deleted: List[str],
        previous_files: Dict[str, FileRecord]
    ) -> Optional[Tuple[ChangeBatchRecord, List[ChangeRecord]]]:
        """Creates a consolidated ChangeBatchRecord if any changes exist."""
        if not created and not modified and not deleted:
            return None

        now_ts = time.time()
        batch_id = f"BATCH_{time.strftime('%Y%m%d_%H%M%S', time.gmtime(now_ts))}_{int(now_ts * 1000)%1000:03d}"

        changes: List[ChangeRecord] = []
        files_changed: List[str] = []

        for fr in created:
            ch = self.analyze_change(fr.rel_path, "CREATED", fr.category, fr, None)
            ch.batch_id = batch_id
            changes.append(ch)
            files_changed.append(fr.rel_path)

        for fr in modified:
            prev = previous_files.get(fr.rel_path)
            ch = self.analyze_change(fr.rel_path, "MODIFIED", fr.category, fr, prev)
            ch.batch_id = batch_id
            changes.append(ch)
            files_changed.append(fr.rel_path)

        for p in deleted:
            prev = previous_files.get(p)
            cat = prev.category if prev else "SOURCE"
            ch = self.analyze_change(p, "DELETED", cat, None, prev)
            ch.batch_id = batch_id
            changes.append(ch)
            files_changed.append(p)

        summary = f"Detected {len(changes)} workspace change(s) across {len(files_changed)} file(s) ({len(created)} created, {len(modified)} modified, {len(deleted)} deleted)."

        batch = ChangeBatchRecord(
            batch_id=batch_id,
            timestamp=now_ts,
            summary=summary,
            files_changed=files_changed,
            change_ids=[c.change_id for c in changes],
        )

        return batch, changes
