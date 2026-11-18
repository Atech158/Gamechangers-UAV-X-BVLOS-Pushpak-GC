"""
Workspace Context Manager.
Coordinates database persistence, scanning, change detection, and per-client acknowledgement cursors.
"""

from __future__ import annotations
import json
import time
from pathlib import Path
from typing import Dict, List, Optional, Any, Set, Tuple

from mcp_workspace_server.config import ServerConfig, DEFAULT_CONFIG
from mcp_workspace_server.security import SecurityManager
from mcp_workspace_server.db import ContextDatabase, FileRecord, ChangeRecord, ChangeBatchRecord, PhaseEventRecord
from mcp_workspace_server.scanner import WorkspaceScanner
from mcp_workspace_server.change_detector import ChangeDetector
from mcp_workspace_server.understanding_engine import ProjectUnderstandingEngine


class ContextManager:
    """Core controller for shared workspace intelligence."""

    def __init__(self, config: ServerConfig = DEFAULT_CONFIG):
        self.config = config
        self.security = SecurityManager(config)
        self.db = ContextDatabase(config.db_path)
        self.scanner = WorkspaceScanner(config, self.security)
        self.change_detector = ChangeDetector(config)
        self.engine = ProjectUnderstandingEngine(config, self.db)

        # Initial bootstrap scan if database is empty
        self.rescan_workspace(initial_bootstrap=True)

    # =========================================================================
    # TOOL 1: get_project_context
    # =========================================================================
    def get_project_context(
        self,
        client_id: str = "chatgpt",
        detail_level: str = "compact"
    ) -> Dict[str, Any]:
        """
        Provides ChatGPT/Claude with the current high-level project understanding.
        detail_level: 'compact' or 'detailed'.
        """
        summary_record = self.db.get_canonical_summary()
        if not summary_record:
            self.rescan_workspace()
            summary_record = self.db.get_canonical_summary()

        version, updated_at, summary_json, markdown_text = summary_record

        # Check unacknowledged changes for this specific client
        unacked = self.get_unacknowledged_changes(client_id)

        if detail_level == "compact":
            return {
                "project_name": summary_json.get("project_name", "UAV-X"),
                "purpose": summary_json.get("purpose", ""),
                "current_phase": summary_json.get("current_phase", "Phase 4"),
                "total_files_indexed": summary_json.get("total_files_indexed", 0),
                "unacknowledged_changes_count": len(unacked),
                "key_modules": summary_json.get("key_modules", {}),
                "constraints": summary_json.get("constraints", []),
                "summary_version": version,
                "last_updated_timestamp": updated_at,
                "note": "Initial ingest complete. Use get_workspace_changes to inspect incremental diffs.",
            }
        else:
            return {
                "project_name": summary_json.get("project_name", "UAV-X"),
                "detailed_markdown": markdown_text,
                "features": summary_json.get("features", []),
                "phases": summary_json.get("phases", []),
                "unacknowledged_changes_count": len(unacked),
                "summary_version": version,
                "last_updated_timestamp": updated_at,
                "note": "Initial ingest complete. Use get_workspace_changes for future checks.",
            }

    # =========================================================================
    # TOOL 2: get_workspace_changes
    # =========================================================================
    def get_workspace_changes(
        self,
        client_id: str = "chatgpt",
        since_cursor: Optional[str] = None,
        limit: int = 20,
        include_details: bool = True,
        path_filter: Optional[str] = None,
        change_categories: Optional[List[str]] = None,
    ) -> Dict[str, Any]:
        """
        Retrieves meaningful workspace changes that this client has not yet acknowledged.
        """
        # Run a quick reconciliation scan first to catch any fresh edits
        self.rescan_workspace(initial_bootstrap=False)

        cursor_record = self.db.get_client_cursor(client_id)
        acked_ids = set(cursor_record.acknowledged_change_ids)

        all_batches = self.db.get_all_batches()
        all_changes_map = {}
        for b in all_batches:
            for ch in self.db.get_changes_by_ids(b.change_ids):
                all_changes_map[ch.change_id] = ch

        # Filter out changes already acknowledged by this client
        unacked_changes = [ch for ch_id, ch in all_changes_map.items() if ch_id not in acked_ids]

        # Apply path filter if provided
        if path_filter:
            unacked_changes = [ch for ch in unacked_changes if path_filter in ch.rel_path]

        # Apply category filter if provided
        if change_categories:
            unacked_changes = [ch for ch in unacked_changes if ch.category in change_categories]

        # Limit results
        paged_changes = unacked_changes[:limit]

        formatted_changes = []
        for ch in paged_changes:
            item = {
                "change_id": ch.change_id,
                "batch_id": ch.batch_id,
                "file_path": ch.rel_path,
                "change_type": ch.change_type,
                "category": ch.category,
                "summary": ch.summary,
                "symbols_affected": ch.symbols_affected,
                "potential_regressions": ch.potential_regressions,
                "timestamp": ch.timestamp,
            }
            if include_details:
                item["diff_snippet"] = ch.diff_snippet
            formatted_changes.append(item)

        latest_batch_id = all_batches[-1].batch_id if all_batches else None

        return {
            "client_id": client_id,
            "total_unacknowledged": len(unacked_changes),
            "changes_returned": len(formatted_changes),
            "latest_available_batch_id": latest_batch_id,
            "last_acknowledged_batch_id": cursor_record.last_acknowledged_batch_id,
            "changes": formatted_changes,
            "instructions": "Call acknowledge_workspace_changes with your client_id and change_ids after processing.",
        }

    # =========================================================================
    # TOOL 3: get_file_context
    # =========================================================================
    def get_file_context(
        self,
        file_path: str,
        start_line: Optional[int] = None,
        end_line: Optional[int] = None
    ) -> Dict[str, Any]:
        """Safely retrieves validated file content with line ranges and secret redaction."""
        try:
            resolved_path = self.security.validate_and_resolve_path(file_path)
            content, total_lines, is_truncated = self.security.safe_read_file(
                resolved_path, start_line, end_line
            )
            rel_path = str(resolved_path.relative_to(self.config.workspace_root))

            return {
                "file_path": rel_path,
                "total_lines": total_lines,
                "start_line": start_line or 1,
                "end_line": end_line or total_lines,
                "is_truncated": is_truncated,
                "content": content,
            }
        except Exception as e:
            return {
                "file_path": file_path,
                "error": str(e),
                "content": "",
            }

    # =========================================================================
    # TOOL 4: search_workspace
    # =========================================================================
    def search_workspace(
        self,
        query: str,
        search_type: str = "code",
        max_results: int = 10
    ) -> Dict[str, Any]:
        """Searches indexed workspace files for code, symbols, or documentation matching query."""
        if not query or not query.strip():
            return {"query": query, "results": []}

        query_lower = query.lower()
        all_files = self.db.get_all_files()
        results = []

        for rel_path, fr in all_files.items():
            if search_type == "symbol" and query_lower in fr.ast_summary.lower():
                results.append({
                    "file_path": rel_path,
                    "match_type": "symbol",
                    "snippet": fr.ast_summary,
                    "category": fr.category,
                })
                continue

            # Check file path match
            if query_lower in rel_path.lower():
                results.append({
                    "file_path": rel_path,
                    "match_type": "file_path",
                    "snippet": f"File: {rel_path} ({fr.category})",
                    "category": fr.category,
                })

            # Check content match
            try:
                full_path = self.config.workspace_root / rel_path
                if full_path.is_file() and fr.size_bytes < 200 * 1024:
                    with open(full_path, "r", encoding="utf-8", errors="replace") as f:
                        for idx, line in enumerate(f, 1):
                            if query_lower in line.lower():
                                results.append({
                                    "file_path": rel_path,
                                    "line_number": idx,
                                    "match_type": "content",
                                    "snippet": self.security.redact_secrets(line.strip()),
                                    "category": fr.category,
                                })
                                if len(results) >= max_results:
                                    break
            except Exception:
                pass

            if len(results) >= max_results:
                break

        return {
            "query": query,
            "total_matches": len(results),
            "results": results[:max_results],
        }

    # =========================================================================
    # TOOL 5: get_feature_status
    # =========================================================================
    def get_feature_status(self, feature_name: str) -> Dict[str, Any]:
        """Determines the implementation status of a specific named feature."""
        all_files = self.db.get_all_files()
        features = self.engine.inspect_features(all_files)

        name_lower = feature_name.lower().strip()
        matched = None
        for f in features:
            if name_lower in f["name"].lower() or f["name"].lower() in name_lower:
                matched = f
                break

        if matched:
            return {
                "feature_name": matched["name"],
                "status": matched["status"],
                "description": matched["description"],
                "supporting_files": matched["supporting_files"],
                "test_files": matched["test_files"],
                "evidence": matched["evidence"],
                "verified": (matched["status"] == "IMPLEMENTED"),
            }

        return {
            "feature_name": feature_name,
            "status": "UNKNOWN",
            "description": "No corresponding feature record found in workspace index.",
            "supporting_files": [],
            "test_files": [],
            "evidence": "Unverified: feature not identified in code analysis.",
            "verified": False,
        }

    # =========================================================================
    # TOOL 6: get_phase_status
    # =========================================================================
    def get_phase_status(self) -> Dict[str, Any]:
        """Retrieves project roadmap, phase progress, and remaining acceptance criteria."""
        return self.engine.inspect_phases()

    # =========================================================================
    # TOOL 7: acknowledge_workspace_changes
    # =========================================================================
    def acknowledge_workspace_changes(
        self,
        client_id: str,
        change_ids: Optional[List[str]] = None,
        cursor: Optional[str] = None
    ) -> Dict[str, Any]:
        """
        Idempotently records that specific changes have been delivered and processed by client_id.
        """
        if not client_id or not client_id.strip():
            return {"status": "ERROR", "message": "client_id is required."}

        target_ids = list(change_ids or [])
        if cursor and not target_ids:
            # If cursor is batch ID, collect all change IDs in that batch
            for b in self.db.get_all_batches():
                if b.batch_id == cursor:
                    target_ids.extend(b.change_ids)

        updated_cursor = self.db.acknowledge_changes(client_id, target_ids, latest_batch_id=cursor)

        return {
            "status": "SUCCESS",
            "client_id": client_id,
            "acknowledged_count": len(updated_cursor.acknowledged_change_ids),
            "last_acknowledged_batch_id": updated_cursor.last_acknowledged_batch_id,
            "timestamp": updated_cursor.cursor_timestamp,
        }

    # =========================================================================
    # TOOL 8: record_phase_event
    # =========================================================================
    def record_phase_event(
        self,
        phase_name: str,
        event_type: str,
        evidence: str = "",
        notes: str = ""
    ) -> Dict[str, Any]:
        """Records explicit phase transitions and user-confirmed milestones."""
        now_ts = time.time()
        event_id = f"EVENT_{int(now_ts * 1000)%1000000:06d}"
        event = PhaseEventRecord(
            event_id=event_id,
            phase_name=phase_name,
            event_type=event_type,
            timestamp=now_ts,
            evidence=evidence,
            notes=notes,
        )
        self.db.record_phase_event(event)

        # Re-generate canonical summary to reflect phase event
        all_files = self.db.get_all_files()
        summary_json, markdown_text = self.engine.generate_canonical_summary(all_files)
        self.db.save_canonical_summary(version=f"v{int(now_ts)}", summary_json=summary_json, markdown_text=markdown_text)

        return {
            "status": "RECORDED",
            "event_id": event_id,
            "phase_name": phase_name,
            "event_type": event_type,
            "timestamp": now_ts,
        }

    # =========================================================================
    # TOOL 9: generate_context_pack
    # =========================================================================
    def generate_context_pack(
        self,
        client_id: str = "chatgpt",
        focus_task: Optional[str] = None,
        output_format: str = "markdown"
    ) -> Dict[str, Any]:
        """Generates a complete, self-contained context pack for a fresh or existing session."""
        summary_record = self.db.get_canonical_summary()
        if not summary_record:
            self.rescan_workspace()
            summary_record = self.db.get_canonical_summary()

        version, updated_at, summary_json, markdown_text = summary_record
        unacked = self.get_unacknowledged_changes(client_id)

        pack_header = f"""# Shared Workspace Intelligence Context Pack
**Workspace**: `{self.config.project_name}` ({self.config.workspace_root})
**Client ID**: `{client_id}` | **Version**: `{version}` | **Generated**: {time.ctime(updated_at)}
"""
        if focus_task:
            pack_header += f"**Current Focus Task**: {focus_task}\n\n"

        unacked_section = "## Recent Unacknowledged Changes\n"
        if unacked:
            for ch in unacked[:10]:
                unacked_section += f"- `[{ch.change_type}]` **{ch.rel_path}**: {ch.summary}\n"
        else:
            unacked_section += "No pending unacknowledged changes for this client.\n"

        full_pack_markdown = f"{pack_header}\n{markdown_text}\n\n{unacked_section}"

        if output_format.lower() == "json":
            return {
                "header": {
                    "project_name": self.config.project_name,
                    "workspace_root": str(self.config.workspace_root),
                    "client_id": client_id,
                    "version": version,
                    "timestamp": updated_at,
                    "focus_task": focus_task,
                },
                "summary": summary_json,
                "unacknowledged_changes": [
                    {"change_id": c.change_id, "file_path": c.rel_path, "type": c.change_type, "summary": c.summary}
                    for c in unacked[:10]
                ],
            }

        return {
            "format": "markdown",
            "context_pack": full_pack_markdown,
            "version": version,
            "client_id": client_id,
        }

    # =========================================================================
    # TOOL 10: rescan_workspace
    # =========================================================================
    def rescan_workspace(self, force_full: bool = False, initial_bootstrap: bool = False) -> Dict[str, Any]:
        """Performs workspace scan, detects new changes, groups batches, and updates summary."""
        previous_files = self.db.get_all_files() if not force_full else {}
        current_files = self.scanner.scan_workspace()

        created, modified, deleted = self.scanner.detect_changes(previous_files, current_files)

        # Update files in DB
        if created or modified:
            self.db.upsert_files(created + modified)
        if deleted:
            self.db.remove_files(deleted)

        batch_result = self.change_detector.create_batch(created, modified, deleted, previous_files)

        new_batch_id = None
        if batch_result:
            batch, changes = batch_result
            self.db.record_change_batch(batch, changes)
            new_batch_id = batch.batch_id

        # Update canonical summary
        all_files = self.db.get_all_files()
        summary_json, markdown_text = self.engine.generate_canonical_summary(all_files)
        version = f"v{int(time.time())}"
        self.db.save_canonical_summary(version=version, summary_json=summary_json, markdown_text=markdown_text)

        return {
            "status": "RESCAN_COMPLETE",
            "total_files_indexed": len(all_files),
            "created_count": len(created),
            "modified_count": len(modified),
            "deleted_count": len(deleted),
            "new_batch_id": new_batch_id,
            "summary_version": version,
        }

    # --- Helper methods ---
    def get_unacknowledged_changes(self, client_id: str) -> List[ChangeRecord]:
        cursor_record = self.db.get_client_cursor(client_id)
        acked_ids = set(cursor_record.acknowledged_change_ids)

        all_batches = self.db.get_all_batches()
        all_changes = []
        for b in all_batches:
            for ch in self.db.get_changes_by_ids(b.change_ids):
                if ch.change_id not in acked_ids:
                    all_changes.append(ch)
        return all_changes
