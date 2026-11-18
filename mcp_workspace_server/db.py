"""
SQLite Persistence Layer for Workspace Intelligence MCP Server.
Tracks file fingerprints, change batches, per-client delivery cursors, and phase milestones.
"""

from __future__ import annotations
import sqlite3
import json
import time
from pathlib import Path
from typing import Dict, List, Optional, Any, Set, Tuple
from dataclasses import dataclass, asdict


@dataclass
class FileRecord:
    rel_path: str
    content_hash: str
    size_bytes: int
    mtime: float
    category: str
    ast_summary: str
    last_scanned: float


@dataclass
class ChangeRecord:
    change_id: str
    batch_id: str
    rel_path: str
    change_type: str  # "CREATED", "MODIFIED", "DELETED", "RENAMED"
    category: str
    summary: str
    symbols_affected: List[str]
    potential_regressions: List[str]
    diff_snippet: str
    timestamp: float


@dataclass
class ChangeBatchRecord:
    batch_id: str
    timestamp: float
    summary: str
    files_changed: List[str]
    change_ids: List[str]


@dataclass
class ClientCursorRecord:
    client_id: str
    last_acknowledged_batch_id: Optional[str]
    cursor_timestamp: float
    acknowledged_change_ids: List[str]


@dataclass
class PhaseEventRecord:
    event_id: str
    phase_name: str
    event_type: str  # "MILESTONE_COMPLETE", "ROADMAP_UPDATE", "PHASE_DECLARED"
    timestamp: float
    evidence: str
    notes: str


class ContextDatabase:
    """Manages transactional local SQLite persistence for context store."""

    def __init__(self, db_path: Path):
        self.db_path = Path(db_path)
        self.db_path.parent.mkdir(parents=True, exist_ok=True)
        self._init_tables()

    def _get_connection(self) -> sqlite3.Connection:
        conn = sqlite3.connect(str(self.db_path), timeout=30.0)
        conn.row_factory = sqlite3.Row
        conn.execute("PRAGMA journal_mode=WAL;")
        conn.execute("PRAGMA synchronous=NORMAL;")
        return conn

    def _init_tables(self) -> None:
        with self._get_connection() as conn:
            conn.executescript("""
            CREATE TABLE IF NOT EXISTS files (
                rel_path TEXT PRIMARY KEY,
                content_hash TEXT NOT NULL,
                size_bytes INTEGER NOT NULL,
                mtime REAL NOT NULL,
                category TEXT NOT NULL,
                ast_summary TEXT NOT NULL,
                last_scanned REAL NOT NULL
            );

            CREATE TABLE IF NOT EXISTS change_batches (
                batch_id TEXT PRIMARY KEY,
                timestamp REAL NOT NULL,
                summary TEXT NOT NULL,
                files_changed TEXT NOT NULL,
                change_ids TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS changes (
                change_id TEXT PRIMARY KEY,
                batch_id TEXT NOT NULL,
                rel_path TEXT NOT NULL,
                change_type TEXT NOT NULL,
                category TEXT NOT NULL,
                summary TEXT NOT NULL,
                symbols_affected TEXT NOT NULL,
                potential_regressions TEXT NOT NULL,
                diff_snippet TEXT NOT NULL,
                timestamp REAL NOT NULL,
                FOREIGN KEY(batch_id) REFERENCES change_batches(batch_id)
            );

            CREATE TABLE IF NOT EXISTS client_cursors (
                client_id TEXT PRIMARY KEY,
                last_acknowledged_batch_id TEXT,
                cursor_timestamp REAL NOT NULL,
                acknowledged_change_ids TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS phase_events (
                event_id TEXT PRIMARY KEY,
                phase_name TEXT NOT NULL,
                event_type TEXT NOT NULL,
                timestamp REAL NOT NULL,
                evidence TEXT NOT NULL,
                notes TEXT NOT NULL
            );

            CREATE TABLE IF NOT EXISTS canonical_summary (
                id INTEGER PRIMARY KEY CHECK (id = 1),
                version TEXT NOT NULL,
                updated_at REAL NOT NULL,
                summary_json TEXT NOT NULL,
                markdown_text TEXT NOT NULL
            );
            """)

    # --- File Record Operations ---
    def get_all_files(self) -> Dict[str, FileRecord]:
        with self._get_connection() as conn:
            cursor = conn.execute("SELECT * FROM files")
            results = {}
            for row in cursor.fetchall():
                results[row["rel_path"]] = FileRecord(
                    rel_path=row["rel_path"],
                    content_hash=row["content_hash"],
                    size_bytes=row["size_bytes"],
                    mtime=row["mtime"],
                    category=row["category"],
                    ast_summary=row["ast_summary"],
                    last_scanned=row["last_scanned"],
                )
            return results

    def upsert_files(self, file_records: List[FileRecord]) -> None:
        with self._get_connection() as conn:
            for fr in file_records:
                conn.execute("""
                INSERT OR REPLACE INTO files (rel_path, content_hash, size_bytes, mtime, category, ast_summary, last_scanned)
                VALUES (?, ?, ?, ?, ?, ?, ?)
                """, (fr.rel_path, fr.content_hash, fr.size_bytes, fr.mtime, fr.category, fr.ast_summary, fr.last_scanned))

    def remove_files(self, rel_paths: List[str]) -> None:
        with self._get_connection() as conn:
            for p in rel_paths:
                conn.execute("DELETE FROM files WHERE rel_path = ?", (p,))

    # --- Change & Batch Operations ---
    def record_change_batch(self, batch: ChangeBatchRecord, changes: List[ChangeRecord]) -> None:
        with self._get_connection() as conn:
            conn.execute("""
            INSERT OR REPLACE INTO change_batches (batch_id, timestamp, summary, files_changed, change_ids)
            VALUES (?, ?, ?, ?, ?)
            """, (batch.batch_id, batch.timestamp, batch.summary, json.dumps(batch.files_changed), json.dumps(batch.change_ids)))

            for ch in changes:
                conn.execute("""
                INSERT OR REPLACE INTO changes (change_id, batch_id, rel_path, change_type, category, summary, symbols_affected, potential_regressions, diff_snippet, timestamp)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """, (ch.change_id, ch.batch_id, ch.rel_path, ch.change_type, ch.category, ch.summary, json.dumps(ch.symbols_affected), json.dumps(ch.potential_regressions), ch.diff_snippet, ch.timestamp))

    def get_all_batches(self) -> List[ChangeBatchRecord]:
        with self._get_connection() as conn:
            cursor = conn.execute("SELECT * FROM change_batches ORDER BY timestamp ASC")
            batches = []
            for row in cursor.fetchall():
                batches.append(ChangeBatchRecord(
                    batch_id=row["batch_id"],
                    timestamp=row["timestamp"],
                    summary=row["summary"],
                    files_changed=json.loads(row["files_changed"]),
                    change_ids=json.loads(row["change_ids"]),
                ))
            return batches

    def get_changes_by_ids(self, change_ids: List[str]) -> List[ChangeRecord]:
        if not change_ids:
            return []
        with self._get_connection() as conn:
            placeholders = ",".join("?" for _ in change_ids)
            cursor = conn.execute(f"SELECT * FROM changes WHERE change_id IN ({placeholders}) ORDER BY timestamp ASC", change_ids)
            changes = []
            for row in cursor.fetchall():
                changes.append(ChangeRecord(
                    change_id=row["change_id"],
                    batch_id=row["batch_id"],
                    rel_path=row["rel_path"],
                    change_type=row["change_type"],
                    category=row["category"],
                    summary=row["summary"],
                    symbols_affected=json.loads(row["symbols_affected"]),
                    potential_regressions=json.loads(row["potential_regressions"]),
                    diff_snippet=row["diff_snippet"],
                    timestamp=row["timestamp"],
                ))
            return changes

    # --- Client Cursor & Acknowledgement Operations ---
    def get_client_cursor(self, client_id: str) -> ClientCursorRecord:
        with self._get_connection() as conn:
            cursor = conn.execute("SELECT * FROM client_cursors WHERE client_id = ?", (client_id,))
            row = cursor.fetchone()
            if row:
                return ClientCursorRecord(
                    client_id=row["client_id"],
                    last_acknowledged_batch_id=row["last_acknowledged_batch_id"],
                    cursor_timestamp=row["cursor_timestamp"],
                    acknowledged_change_ids=json.loads(row["acknowledged_change_ids"]),
                )
            return ClientCursorRecord(
                client_id=client_id,
                last_acknowledged_batch_id=None,
                cursor_timestamp=0.0,
                acknowledged_change_ids=[],
            )

    def acknowledge_changes(self, client_id: str, change_ids: List[str], latest_batch_id: Optional[str] = None) -> ClientCursorRecord:
        """Idempotently records acknowledged changes for a specific client."""
        current = self.get_client_cursor(client_id)
        current_set = set(current.acknowledged_change_ids)
        current_set.update(change_ids)

        new_batch_id = latest_batch_id if latest_batch_id is not None else current.last_acknowledged_batch_id
        now_ts = time.time()

        with self._get_connection() as conn:
            conn.execute("""
            INSERT OR REPLACE INTO client_cursors (client_id, last_acknowledged_batch_id, cursor_timestamp, acknowledged_change_ids)
            VALUES (?, ?, ?, ?)
            """, (client_id, new_batch_id, now_ts, json.dumps(list(current_set))))

        return ClientCursorRecord(
            client_id=client_id,
            last_acknowledged_batch_id=new_batch_id,
            cursor_timestamp=now_ts,
            acknowledged_change_ids=list(current_set),
        )

    def reset_client_cursor(self, client_id: str) -> None:
        with self._get_connection() as conn:
            conn.execute("DELETE FROM client_cursors WHERE client_id = ?", (client_id,))

    # --- Phase Events ---
    def record_phase_event(self, event: PhaseEventRecord) -> None:
        with self._get_connection() as conn:
            conn.execute("""
            INSERT OR REPLACE INTO phase_events (event_id, phase_name, event_type, timestamp, evidence, notes)
            VALUES (?, ?, ?, ?, ?, ?)
            """, (event.event_id, event.phase_name, event.event_type, event.timestamp, event.evidence, event.notes))

    def get_phase_events(self) -> List[PhaseEventRecord]:
        with self._get_connection() as conn:
            cursor = conn.execute("SELECT * FROM phase_events ORDER BY timestamp ASC")
            events = []
            for row in cursor.fetchall():
                events.append(PhaseEventRecord(
                    event_id=row["event_id"],
                    phase_name=row["phase_name"],
                    event_type=row["event_type"],
                    timestamp=row["timestamp"],
                    evidence=row["evidence"],
                    notes=row["notes"],
                ))
            return events

    # --- Canonical Summary Snapshot ---
    def save_canonical_summary(self, version: str, summary_json: Dict[str, Any], markdown_text: str) -> None:
        with self._get_connection() as conn:
            conn.execute("""
            INSERT OR REPLACE INTO canonical_summary (id, version, updated_at, summary_json, markdown_text)
            VALUES (1, ?, ?, ?, ?)
            """, (version, time.time(), json.dumps(summary_json), markdown_text))

    def get_canonical_summary(self) -> Optional[Tuple[str, float, Dict[str, Any], str]]:
        with self._get_connection() as conn:
            cursor = conn.execute("SELECT * FROM canonical_summary WHERE id = 1")
            row = cursor.fetchone()
            if row:
                return (
                    row["version"],
                    row["updated_at"],
                    json.loads(row["summary_json"]),
                    row["markdown_text"],
                )
            return None
